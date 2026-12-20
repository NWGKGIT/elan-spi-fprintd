package fprintd

import (
	"context"
	"errors"
	"fmt"
	"log"
	"os/user"
	"strconv"
	"sync"
	"time"

	"github.com/NWGKGIT/elan-spi-fprintd/internal/elanspi"
	"github.com/NWGKGIT/elan-spi-fprintd/internal/sigfm"
	"github.com/NWGKGIT/elan-spi-fprintd/internal/store"
	"github.com/godbus/dbus/v5"
	"github.com/godbus/dbus/v5/introspect"
	"github.com/godbus/dbus/v5/prop"
)

const (
	BusName      = "net.reactivated.Fprint"
	ManagerPath  = dbus.ObjectPath("/net/reactivated/Fprint/Manager")
	DevicePath   = dbus.ObjectPath("/net/reactivated/Fprint/Device/0")
	ManagerIface = "net.reactivated.Fprint.Manager"
	DeviceIface  = "net.reactivated.Fprint.Device"

	DefaultEnrollStages = 15
	MinKeypoints        = 55
)

// Standard freedesktop fprintd D-Bus error names.
const (
	errClaimDevice       = "net.reactivated.Fprint.Error.ClaimDevice"
	errAlreadyInUse      = "net.reactivated.Fprint.Error.AlreadyInUse"
	errInternal          = "net.reactivated.Fprint.Error.Internal"
	errPermissionDenied  = "net.reactivated.Fprint.Error.PermissionDenied"
	errNoEnrolledPrints  = "net.reactivated.Fprint.Error.NoEnrolledPrints"
	errNoAction          = "net.reactivated.Fprint.Error.NoActionInProgress"
	errInvalidFingername = "net.reactivated.Fprint.Error.InvalidFingername"
	errNoSuchDevice      = "net.reactivated.Fprint.Error.NoSuchDevice"
)

// Sensor abstracts the ELAN SPI driver for D-Bus testing and lifecycle management.
type Sensor interface {
	Init(ctx context.Context) error
	Capture(ctx context.Context, onEvent func(elanspi.CaptureEvent)) (*elanspi.Image, error)
	Close() error
}

// SensorFactory opens a fresh Sensor handle when a client claims the device.
type SensorFactory func() (Sensor, string, error)

// Service implements net.reactivated.Fprint.Manager and Device on D-Bus.
type Service struct {
	conn      *dbus.Conn
	store     *store.Store
	factory   SensorFactory
	threshold int
	stages    int

	// resolveUser overrides D-Bus UID lookup in unit tests when conn == nil.
	resolveUser func(sender dbus.Sender, username string) (string, *dbus.Error)
	// onEmit observes emitted signals in unit tests when conn == nil.
	onEmit func(member string, args ...any)

	// Cached clean empty-pad calibration baseline shared across Claims so a
	// finger resting on the sensor at Claim time never poisons calibration.
	baselineMu sync.Mutex
	baseline   *elanspi.CalibBaseline

	dev *Device
}

// Config configures the D-Bus fingerprint daemon.
type Config struct {
	Store     *store.Store
	Factory   SensorFactory
	Threshold int
	Stages    int
	DevName   string
	ScanType  string
}

// NewService constructs a D-Bus fprintd-compatible service.
func NewService(conn *dbus.Conn, cfg Config) (*Service, error) {
	if cfg.Threshold <= 0 {
		cfg.Threshold = sigfm.DefaultThreshold
	}
	if cfg.Stages <= 0 {
		cfg.Stages = DefaultEnrollStages
	}
	if cfg.DevName == "" {
		cfg.DevName = "ELAN SPI Embedded Fingerprint Sensor"
	}
	if cfg.ScanType == "" {
		cfg.ScanType = "press"
	}

	svc := &Service{
		conn:      conn,
		store:     cfg.Store,
		factory:   cfg.Factory,
		threshold: cfg.Threshold,
		stages:    cfg.Stages,
	}
	svc.dev = &Device{
		svc:      svc,
		devName:  cfg.DevName,
		scanType: cfg.ScanType,
	}
	return svc, nil
}

// Export registers Manager and Device on the D-Bus connection and claims BusName.
func (s *Service) Export() error {
	mgr := &Manager{svc: s}
	if err := s.conn.Export(mgr, ManagerPath, ManagerIface); err != nil {
		return fmt.Errorf("exporting Manager: %w", err)
	}
	if err := s.conn.Export(introspect.Introspectable(managerIntrospectXML), ManagerPath, "org.freedesktop.DBus.Introspectable"); err != nil {
		return fmt.Errorf("exporting Manager introspect: %w", err)
	}

	if err := s.conn.Export(s.dev, DevicePath, DeviceIface); err != nil {
		return fmt.Errorf("exporting Device: %w", err)
	}
	props, err := prop.Export(s.conn, DevicePath, map[string]map[string]*prop.Prop{
		DeviceIface: {
			"name": {
				Value:    s.dev.devName,
				Writable: false,
				Emit:     prop.EmitTrue,
			},
			"num-enroll-stages": {
				Value:    int32(s.stages),
				Writable: false,
				Emit:     prop.EmitTrue,
			},
			"scan-type": {
				Value:    s.dev.scanType,
				Writable: false,
				Emit:     prop.EmitTrue,
			},
			"finger-present": {
				Value:    false,
				Writable: false,
				Emit:     prop.EmitTrue,
			},
			"finger-needed": {
				Value:    false,
				Writable: false,
				Emit:     prop.EmitTrue,
			},
		},
	})
	if err != nil {
		return fmt.Errorf("exporting Device properties: %w", err)
	}
	s.dev.props = props

	if err := s.conn.Export(introspect.Introspectable(deviceIntrospectXML), DevicePath, "org.freedesktop.DBus.Introspectable"); err != nil {
		return fmt.Errorf("exporting Device introspect: %w", err)
	}

	// Watch NameOwnerChanged so crashed/aborted PAM clients immediately release the device.
	if err := s.conn.AddMatchSignal(
		dbus.WithMatchInterface("org.freedesktop.DBus"),
		dbus.WithMatchMember("NameOwnerChanged"),
	); err != nil {
		return fmt.Errorf("subscribing to NameOwnerChanged: %w", err)
	}
	sigCh := make(chan *dbus.Signal, 32)
	s.conn.Signal(sigCh)
	go s.watchDisconnections(sigCh)

	reply, err := s.conn.RequestName(BusName, dbus.NameFlagDoNotQueue)
	if err != nil {
		return fmt.Errorf("requesting D-Bus name %s: %w", BusName, err)
	}
	if reply != dbus.RequestNameReplyPrimaryOwner {
		return fmt.Errorf("D-Bus name %s is already owned by another service (is fprintd running?)", BusName)
	}
	return nil
}

func (s *Service) watchDisconnections(ch <-chan *dbus.Signal) {
	for sig := range ch {
		if sig.Name != "org.freedesktop.DBus.NameOwnerChanged" || len(sig.Body) < 3 {
			continue
		}
		name, _ := sig.Body[0].(string)
		newOwner, _ := sig.Body[2].(string)
		if name != "" && newOwner == "" {
			s.dev.releaseIfOwner(dbus.Sender(name))
		}
	}
}

// Close cancels any active operations and releases hardware.
func (s *Service) Close() {
	s.dev.forceRelease()
}

// resolveAndAuthorize resolves empty username to the D-Bus caller and enforces
// that non-root callers may only act on their own user account.
func (s *Service) resolveAndAuthorize(sender dbus.Sender, username string) (string, *dbus.Error) {
	if s.resolveUser != nil {
		return s.resolveUser(sender, username)
	}
	var callerUID uint32
	if err := s.conn.BusObject().Call("org.freedesktop.DBus.GetConnectionUnixUser", 0, string(sender)).Store(&callerUID); err != nil {
		return "", dbus.NewError(errPermissionDenied, []any{"unable to determine caller UID"})
	}

	if username == "" {
		u, err := user.LookupId(strconv.FormatUint(uint64(callerUID), 10))
		if err != nil {
			return "", dbus.NewError(errInternal, []any{"unable to look up caller username"})
		}
		return u.Username, nil
	}

	if !store.IsValidUsername(username) {
		return "", dbus.NewError(errPermissionDenied, []any{"invalid username"})
	}

	if callerUID == 0 {
		return username, nil
	}

	u, err := user.Lookup(username)
	if err != nil {
		return "", dbus.NewError(errPermissionDenied, []any{"unknown user"})
	}
	targetUID, err := strconv.ParseUint(u.Uid, 10, 32)
	if err != nil || uint32(targetUID) != callerUID {
		return "", dbus.NewError(errPermissionDenied, []any{"cannot manage fingerprints for another user"})
	}
	return username, nil
}

// Manager exports net.reactivated.Fprint.Manager.
type Manager struct {
	svc *Service
}

func (m *Manager) GetDevices() ([]dbus.ObjectPath, *dbus.Error) {
	return []dbus.ObjectPath{DevicePath}, nil
}

func (m *Manager) GetDefaultDevice() (dbus.ObjectPath, *dbus.Error) {
	return DevicePath, nil
}

// Device exports net.reactivated.Fprint.Device.
type Device struct {
	svc      *Service
	devName  string
	scanType string
	props    *prop.Properties

	mu           sync.Mutex
	claimedBy    dbus.Sender
	claimedUser  string
	sensor       Sensor
	action       string // "", "verify", "enroll"
	actionCancel context.CancelFunc
	actionDone   chan struct{}
}

func (d *Device) setProp(name string, val any) {
	if d.props != nil {
		d.props.SetMust(DeviceIface, name, val)
	}
}

func (d *Device) emit(member string, args ...any) {
	if d.svc.onEmit != nil {
		d.svc.onEmit(member, args...)
	}
	if d.svc.conn != nil {
		_ = d.svc.conn.Emit(DevicePath, DeviceIface+"."+member, args...)
	}
}

func (d *Device) ListEnrolledFingers(sender dbus.Sender, username string) ([]string, *dbus.Error) {
	resolved, derr := d.svc.resolveAndAuthorize(sender, username)
	if derr != nil {
		return nil, derr
	}
	fingers, err := d.svc.store.ListFingers(resolved)
	if err != nil {
		return nil, dbus.NewError(errInternal, []any{err.Error()})
	}
	if len(fingers) == 0 {
		return nil, dbus.NewError(errNoEnrolledPrints, []any{"Failed to discover prints"})
	}
	return fingers, nil
}

func (d *Device) DeleteEnrolledFingers(sender dbus.Sender, username string) *dbus.Error {
	resolved, derr := d.svc.resolveAndAuthorize(sender, username)
	if derr != nil {
		return derr
	}
	if err := d.svc.store.DeleteAll(resolved); err != nil {
		return dbus.NewError(errInternal, []any{err.Error()})
	}
	return nil
}

func (d *Device) DeleteEnrolledFingers2(sender dbus.Sender) *dbus.Error {
	d.mu.Lock()
	if d.claimedBy != sender {
		d.mu.Unlock()
		return dbus.NewError(errClaimDevice, []any{"Device is not claimed by caller"})
	}
	targetUser := d.claimedUser
	d.mu.Unlock()

	if err := d.svc.store.DeleteAll(targetUser); err != nil {
		return dbus.NewError(errInternal, []any{err.Error()})
	}
	return nil
}

func (d *Device) DeleteEnrolledFinger(sender dbus.Sender, fingerName string) *dbus.Error {
	d.mu.Lock()
	if d.claimedBy != sender {
		d.mu.Unlock()
		return dbus.NewError(errClaimDevice, []any{"Device is not claimed by caller"})
	}
	targetUser := d.claimedUser
	d.mu.Unlock()

	if !store.IsValidFinger(fingerName) {
		return dbus.NewError(errInvalidFingername, []any{"Invalid finger name"})
	}
	if err := d.svc.store.DeleteFinger(targetUser, fingerName); err != nil {
		return dbus.NewError(errInternal, []any{err.Error()})
	}
	return nil
}

func (d *Device) Claim(sender dbus.Sender, username string) *dbus.Error {
	resolved, derr := d.svc.resolveAndAuthorize(sender, username)
	if derr != nil {
		return derr
	}

	d.mu.Lock()
	if d.claimedBy != "" {
		d.mu.Unlock()
		return dbus.NewError(errAlreadyInUse, []any{"Device was already claimed"})
	}
	d.claimedBy = sender
	d.claimedUser = resolved
	d.mu.Unlock()

	sensor, name, err := d.svc.factory()
	if err != nil {
		d.mu.Lock()
		d.claimedBy = ""
		d.claimedUser = ""
		d.mu.Unlock()
		log.Printf("elan-spi-fprintd: failed opening sensor on claim: %v", err)
		return dbus.NewError(errInternal, []any{err.Error()})
	}

	if setter, ok := sensor.(interface{ SetBaseline(*elanspi.CalibBaseline) }); ok {
		d.svc.baselineMu.Lock()
		b := d.svc.baseline
		d.svc.baselineMu.Unlock()
		if b != nil {
			setter.SetBaseline(b)
		}
	}

	d.mu.Lock()
	if d.claimedBy != sender {
		d.mu.Unlock()
		_ = sensor.Close()
		return dbus.NewError(errClaimDevice, []any{"Claim cancelled"})
	}
	d.sensor = sensor
	if name != "" && name != d.devName {
		d.devName = name
		d.setProp("name", name)
	}
	d.mu.Unlock()

	log.Printf("elan-spi-fprintd: claimed for user %q by %s", resolved, sender)
	return nil
}

func (d *Device) Release(sender dbus.Sender) *dbus.Error {
	d.mu.Lock()
	if d.claimedBy != sender {
		d.mu.Unlock()
		return dbus.NewError(errClaimDevice, []any{"Device is not claimed by caller"})
	}
	d.mu.Unlock()

	d.forceRelease()
	log.Printf("elan-spi-fprintd: released by %s", sender)
	return nil
}

func (d *Device) releaseIfOwner(sender dbus.Sender) {
	d.mu.Lock()
	owned := d.claimedBy == sender
	d.mu.Unlock()
	if owned {
		log.Printf("elan-spi-fprintd: client %s disconnected; auto-releasing device", sender)
		d.forceRelease()
	}
}

func (d *Device) stopActionLocked() chan struct{} {
	if d.actionCancel != nil {
		d.actionCancel()
		d.actionCancel = nil
	}
	return d.actionDone
}

func (d *Device) forceRelease() {
	d.mu.Lock()
	done := d.stopActionLocked()
	d.mu.Unlock()

	if done != nil {
		<-done
	}

	d.mu.Lock()
	sensor := d.sensor
	d.sensor = nil
	d.claimedBy = ""
	d.claimedUser = ""
	d.action = ""
	d.actionDone = nil
	d.mu.Unlock()

	d.setProp("finger-needed", false)
	d.setProp("finger-present", false)
	if sensor != nil {
		_ = sensor.Close()
	}
}

func (d *Device) VerifyStart(sender dbus.Sender, fingerName string) *dbus.Error {
	d.mu.Lock()
	if d.claimedBy != sender {
		d.mu.Unlock()
		return dbus.NewError(errClaimDevice, []any{"Device is not claimed by caller"})
	}
	if d.action != "" {
		d.mu.Unlock()
		return dbus.NewError(errAlreadyInUse, []any{"Action already in progress"})
	}
	targetUser := d.claimedUser
	sensor := d.sensor
	d.mu.Unlock()

	if fingerName == "" {
		fingerName = "any"
	}
	if fingerName != "any" && !store.IsValidFinger(fingerName) {
		return dbus.NewError(errInvalidFingername, []any{"Invalid finger name"})
	}

	enrolledMap, selectedFinger, derr := d.loadTemplatesForVerify(targetUser, fingerName)
	if derr != nil {
		return derr
	}

	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})

	d.mu.Lock()
	if d.claimedBy != sender || d.action != "" {
		d.mu.Unlock()
		cancel()
		return dbus.NewError(errAlreadyInUse, []any{"Device state changed"})
	}
	d.action = "verify"
	d.actionCancel = cancel
	d.actionDone = done
	d.mu.Unlock()

	// Do NOT emit VerifyFingerSelected before VerifyStart returns: pam_fprintd
	// only sets verify_started=true inside VerifyStart's async reply callback,
	// and discards any VerifyFingerSelected signal delivered earlier.
	go d.runVerify(ctx, done, sensor, enrolledMap, selectedFinger)
	return nil
}

func (d *Device) loadTemplatesForVerify(username, fingerName string) (map[string][]*sigfm.Template, string, *dbus.Error) {
	out := make(map[string][]*sigfm.Template)
	if fingerName == "any" {
		fingers, err := d.svc.store.ListFingers(username)
		if err != nil {
			return nil, "", dbus.NewError(errInternal, []any{err.Error()})
		}
		if len(fingers) == 0 {
			return nil, "", dbus.NewError(errNoEnrolledPrints, []any{"No fingers enrolled"})
		}
		for _, f := range fingers {
			tpls, err := d.svc.store.LoadFinger(username, f)
			if err == nil && len(tpls) > 0 {
				out[f] = tpls
			}
		}
		if len(out) == 0 {
			return nil, "", dbus.NewError(errNoEnrolledPrints, []any{"No readable enrolled prints"})
		}
		if len(fingers) == 1 {
			return out, fingers[0], nil
		}
		return out, "any", nil
	}

	tpls, err := d.svc.store.LoadFinger(username, fingerName)
	if err != nil || len(tpls) == 0 {
		return nil, "", dbus.NewError(errNoEnrolledPrints, []any{"Finger not enrolled"})
	}
	out[fingerName] = tpls
	return out, fingerName, nil
}

func (d *Device) runVerify(ctx context.Context, done chan struct{}, sensor Sensor, enrolled map[string][]*sigfm.Template, selectedFinger string) {
	defer func() {
		d.setProp("finger-needed", false)
		d.setProp("finger-present", false)
		d.mu.Lock()
		d.action = ""
		d.actionCancel = nil
		d.actionDone = nil
		d.mu.Unlock()
		close(done)
	}()

	// Yield briefly so D-Bus flushes VerifyStart's method return before we
	// emit VerifyFingerSelected (even when sensor.Init is already cached).
	if err := sensor.Init(ctx); err != nil {
		if ctx.Err() != nil {
			return
		}
		log.Printf("elan-spi-fprintd: verify init failed: %v", err)
		d.emit("VerifyStatus", "verify-unknown-error", true)
		return
	}
	d.cacheCleanBaseline(sensor)
	if c, ok := sensor.(interface{ Calibration() elanspi.CalibInfo }); ok {
		cal := c.Calibration()
		log.Printf("elan-spi-fprintd: ready (%s gdac=0x%04x bg_mean=%d bg_std=%d cached=%v)",
			cal.SensorName, cal.GDAC, cal.BGMean, cal.BGStddev, cal.FromCache)
	}
	if d.svc.conn != nil {
		select {
		case <-ctx.Done():
			return
		case <-time.After(20 * time.Millisecond):
		}
	}
	d.setProp("finger-needed", true)
	d.emit("VerifyFingerSelected", selectedFinger)

	for {
		if ctx.Err() != nil {
			return
		}
		img, err := sensor.Capture(ctx, func(ev elanspi.CaptureEvent) {
			d.setProp("finger-present", ev == elanspi.EventFingerPresent)
		})
		if err != nil {
			if ctx.Err() != nil {
				return
			}
			if errors.Is(err, elanspi.ErrFingerNotCentered) {
				d.emit("VerifyStatus", "verify-finger-not-centered", false)
				continue
			}
			if errors.Is(err, elanspi.ErrSwipeTooShort) {
				if d.scanType == "press" {
					d.emit("VerifyStatus", "verify-retry-scan", false)
				} else {
					d.emit("VerifyStatus", "verify-swipe-too-short", false)
				}
				continue
			}
			log.Printf("elan-spi-fprintd: verify capture error: %v", err)
			d.emit("VerifyStatus", "verify-unknown-error", true)
			return
		}

		probe := sigfm.Extract(img.Data, img.Width, img.Height)
		if len(probe.Keypoints) < MinKeypoints {
			d.emit("VerifyStatus", "verify-retry-scan", false)
			continue
		}

		var best sigfm.MatchStats
		bestFinger := ""
		for finger, tpls := range enrolled {
			for _, tpl := range tpls {
				st := sigfm.MatchStatsSymmetric(probe, tpl)
				if st.Score > best.Score || (st.Score == best.Score && st.RigidInliers > best.RigidInliers) {
					best = st
					bestFinger = finger
				}
			}
		}

		log.Printf("elan-spi-fprintd: verify score=%d (inliers=%d sigfm=%d ratio=%d threshold=%d finger=%s keypoints=%d)",
			best.Score, best.RigidInliers, best.SIGFMScore, best.RatioPassed, d.svc.threshold, bestFinger, len(probe.Keypoints))

		if best.Score >= d.svc.threshold {
			d.emit("VerifyStatus", "verify-match", true)
		} else {
			d.emit("VerifyStatus", "verify-no-match", true)
		}
		return
	}
}

func (d *Device) VerifyStop(sender dbus.Sender) *dbus.Error {
	d.mu.Lock()
	if d.claimedBy != sender {
		d.mu.Unlock()
		return dbus.NewError(errClaimDevice, []any{"Device is not claimed by caller"})
	}
	if d.action == "" {
		// Upstream fprintd clients (fprintd-verify, pam_fprintd) always call
		// VerifyStop after VerifyStatus(done=true). Treat as a clean no-op.
		d.mu.Unlock()
		return nil
	}
	if d.action != "verify" {
		d.mu.Unlock()
		return dbus.NewError(errNoAction, []any{"No verify in progress"})
	}
	done := d.stopActionLocked()
	d.mu.Unlock()

	if done != nil {
		<-done
	}
	return nil
}

func (d *Device) EnrollStart(sender dbus.Sender, fingerName string) *dbus.Error {
	d.mu.Lock()
	if d.claimedBy != sender {
		d.mu.Unlock()
		return dbus.NewError(errClaimDevice, []any{"Device is not claimed by caller"})
	}
	if d.action != "" {
		d.mu.Unlock()
		return dbus.NewError(errAlreadyInUse, []any{"Action already in progress"})
	}
	targetUser := d.claimedUser
	sensor := d.sensor
	d.mu.Unlock()

	if fingerName == "" {
		fingerName = "right-index-finger"
	}
	if !store.IsValidFinger(fingerName) {
		return dbus.NewError(errInvalidFingername, []any{"Invalid finger name"})
	}

	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})

	d.mu.Lock()
	if d.claimedBy != sender || d.action != "" {
		d.mu.Unlock()
		cancel()
		return dbus.NewError(errAlreadyInUse, []any{"Device state changed"})
	}
	d.action = "enroll"
	d.actionCancel = cancel
	d.actionDone = done
	d.mu.Unlock()

	d.setProp("finger-needed", true)
	go d.runEnroll(ctx, done, sensor, targetUser, fingerName)
	return nil
}

func (d *Device) runEnroll(ctx context.Context, done chan struct{}, sensor Sensor, username, fingerName string) {
	defer func() {
		d.setProp("finger-needed", false)
		d.setProp("finger-present", false)
		d.mu.Lock()
		d.action = ""
		d.actionCancel = nil
		d.actionDone = nil
		d.mu.Unlock()
		close(done)
	}()

	if err := sensor.Init(ctx); err != nil {
		if ctx.Err() != nil {
			return
		}
		log.Printf("elan-spi-fprintd: enroll init failed: %v", err)
		d.emit("EnrollStatus", "enroll-unknown-error", true)
		return
	}
	d.cacheCleanBaseline(sensor)
	if c, ok := sensor.(interface{ Calibration() elanspi.CalibInfo }); ok {
		cal := c.Calibration()
		log.Printf("elan-spi-fprintd: enroll ready (%s gdac=0x%04x bg_mean=%d bg_std=%d cached=%v)",
			cal.SensorName, cal.GDAC, cal.BGMean, cal.BGStddev, cal.FromCache)
	}

	templates := make([]*sigfm.Template, 0, d.svc.stages)
	for len(templates) < d.svc.stages {
		if ctx.Err() != nil {
			return
		}
		img, err := sensor.Capture(ctx, func(ev elanspi.CaptureEvent) {
			d.setProp("finger-present", ev == elanspi.EventFingerPresent)
		})
		if err != nil {
			if ctx.Err() != nil {
				return
			}
			if errors.Is(err, elanspi.ErrFingerNotCentered) {
				d.emit("EnrollStatus", "enroll-finger-not-centered", false)
				continue
			}
			if errors.Is(err, elanspi.ErrSwipeTooShort) {
				if d.scanType == "press" {
					d.emit("EnrollStatus", "enroll-retry-scan", false)
				} else {
					d.emit("EnrollStatus", "enroll-swipe-too-short", false)
				}
				continue
			}
			log.Printf("elan-spi-fprintd: enroll capture error: %v", err)
			d.emit("EnrollStatus", "enroll-unknown-error", true)
			return
		}

		tpl := sigfm.Extract(img.Data, img.Width, img.Height)
		if len(tpl.Keypoints) < MinKeypoints {
			d.emit("EnrollStatus", "enroll-retry-scan", false)
			continue
		}

		templates = append(templates, tpl)
		log.Printf("elan-spi-fprintd: enroll stage %d/%d captured (keypoints=%d)",
			len(templates), d.svc.stages, len(tpl.Keypoints))

		if len(templates) < d.svc.stages {
			d.emit("EnrollStatus", "enroll-stage-passed", false)
		}
	}

	if err := d.svc.store.SaveFinger(username, fingerName, templates); err != nil {
		log.Printf("elan-spi-fprintd: saving templates failed: %v", err)
		d.emit("EnrollStatus", "enroll-failed", true)
		return
	}

	log.Printf("elan-spi-fprintd: enrolled %s for %s (%d stages)", fingerName, username, len(templates))
	d.emit("EnrollStatus", "enroll-completed", true)
}

// WarmBaseline opens the sensor once at daemon startup (when the pad is idle)
// to record a verified clean empty-pad GDAC + background snapshot.
func (s *Service) WarmBaseline(ctx context.Context) {
	sensor, _, err := s.factory()
	if err != nil {
		log.Printf("elan-spi-fprintd: startup baseline warm skipped: %v", err)
		return
	}
	defer sensor.Close()
	if err := sensor.Init(ctx); err != nil {
		log.Printf("elan-spi-fprintd: startup baseline warm failed: %v", err)
		return
	}
	s.dev.cacheCleanBaseline(sensor)
	if c, ok := sensor.(interface{ Calibration() elanspi.CalibInfo }); ok {
		cal := c.Calibration()
		log.Printf("elan-spi-fprintd: startup baseline cached (%s gdac=0x%04x bg_mean=%d bg_std=%d)",
			cal.SensorName, cal.GDAC, cal.BGMean, cal.BGStddev)
	}
}

func (d *Device) cacheCleanBaseline(sensor Sensor) {
	exporter, ok := sensor.(interface{ ExportBaseline() *elanspi.CalibBaseline })
	if !ok {
		return
	}
	b := exporter.ExportBaseline()
	if b == nil {
		return
	}
	d.svc.baselineMu.Lock()
	d.svc.baseline = b
	d.svc.baselineMu.Unlock()
}

func (d *Device) EnrollStop(sender dbus.Sender) *dbus.Error {
	d.mu.Lock()
	if d.claimedBy != sender {
		d.mu.Unlock()
		return dbus.NewError(errClaimDevice, []any{"Device is not claimed by caller"})
	}
	if d.action == "" {
		// fprintd-enroll always calls EnrollStop after enroll-completed.
		d.mu.Unlock()
		return nil
	}
	if d.action != "enroll" {
		d.mu.Unlock()
		return dbus.NewError(errNoAction, []any{"No enroll in progress"})
	}
	done := d.stopActionLocked()
	d.mu.Unlock()

	if done != nil {
		<-done
	}
	return nil
}

const managerIntrospectXML = `<node>
  <interface name="net.reactivated.Fprint.Manager">
    <method name="GetDevices">
      <arg name="devices" type="ao" direction="out"/>
    </method>
    <method name="GetDefaultDevice">
      <arg name="device" type="o" direction="out"/>
    </method>
  </interface>
  <interface name="org.freedesktop.DBus.Introspectable">
    <method name="Introspect">
      <arg name="xml" type="s" direction="out"/>
    </method>
  </interface>
</node>`

const deviceIntrospectXML = `<node>
  <interface name="net.reactivated.Fprint.Device">
    <method name="ListEnrolledFingers">
      <arg name="username" type="s" direction="in"/>
      <arg name="enrolled_fingers" type="as" direction="out"/>
    </method>
    <method name="DeleteEnrolledFingers">
      <arg name="username" type="s" direction="in"/>
    </method>
    <method name="DeleteEnrolledFingers2"/>
    <method name="DeleteEnrolledFinger">
      <arg name="finger_name" type="s" direction="in"/>
    </method>
    <method name="Claim">
      <arg name="username" type="s" direction="in"/>
    </method>
    <method name="Release"/>
    <method name="VerifyStart">
      <arg name="finger_name" type="s" direction="in"/>
    </method>
    <method name="VerifyStop"/>
    <method name="EnrollStart">
      <arg name="finger_name" type="s" direction="in"/>
    </method>
    <method name="EnrollStop"/>
    <signal name="VerifyFingerSelected">
      <arg name="finger_name" type="s"/>
    </signal>
    <signal name="VerifyStatus">
      <arg name="result" type="s"/>
      <arg name="done" type="b"/>
    </signal>
    <signal name="EnrollStatus">
      <arg name="result" type="s"/>
      <arg name="done" type="b"/>
    </signal>
    <property name="name" type="s" access="read"/>
    <property name="num-enroll-stages" type="i" access="read"/>
    <property name="scan-type" type="s" access="read"/>
    <property name="finger-present" type="b" access="read"/>
    <property name="finger-needed" type="b" access="read"/>
  </interface>
  <interface name="org.freedesktop.DBus.Properties">
    <method name="Get">
      <arg name="interface_name" type="s" direction="in"/>
      <arg name="property_name" type="s" direction="in"/>
      <arg name="value" type="v" direction="out"/>
    </method>
    <method name="GetAll">
      <arg name="interface_name" type="s" direction="in"/>
      <arg name="properties" type="a{sv}" direction="out"/>
    </method>
    <signal name="PropertiesChanged">
      <arg name="interface_name" type="s"/>
      <arg name="changed_properties" type="a{sv}"/>
      <arg name="invalidated_properties" type="as"/>
    </signal>
  </interface>
  <interface name="org.freedesktop.DBus.Introspectable">
    <method name="Introspect">
      <arg name="xml" type="s" direction="out"/>
    </method>
  </interface>
</node>`
