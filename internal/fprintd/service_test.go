package fprintd

import (
	"context"
	"math"
	"math/rand"
	"sync"
	"testing"
	"time"

	"github.com/NWGKGIT/elan-spi-fprintd/internal/elanspi"
	"github.com/NWGKGIT/elan-spi-fprintd/internal/store"
	"github.com/godbus/dbus/v5"
)

type mockSensor struct {
	mu      sync.Mutex
	swipes  []*elanspi.Image
	errs    []error
	idx     int
	closed  bool
	initted bool
}

func (m *mockSensor) Init(ctx context.Context) error {
	m.mu.Lock()
	m.initted = true
	m.mu.Unlock()
	return nil
}

func (m *mockSensor) Capture(ctx context.Context, onEvent func(elanspi.CaptureEvent)) (*elanspi.Image, error) {
	m.mu.Lock()
	i := m.idx
	m.idx++
	var img *elanspi.Image
	var err error
	if i < len(m.errs) && m.errs[i] != nil {
		err = m.errs[i]
	} else if i < len(m.swipes) {
		img = m.swipes[i]
	} else {
		m.mu.Unlock()
		<-ctx.Done()
		return nil, ctx.Err()
	}
	m.mu.Unlock()

	if onEvent != nil {
		onEvent(elanspi.EventFingerPresent)
		onEvent(elanspi.EventFingerRemoved)
	}
	return img, err
}

func (m *mockSensor) Close() error {
	m.mu.Lock()
	m.closed = true
	m.mu.Unlock()
	return nil
}

func synthSwipe(seed int64, shiftX, shiftY float64) *elanspi.Image {
	const w, h = 120, 200
	rng := rand.New(rand.NewSource(seed))
	type feat struct {
		cx, cy, r, s, ang float64
		kind              int
	}
	feats := make([]feat, 80)
	for i := range feats {
		feats[i] = feat{
			cx:   10 + rng.Float64()*100,
			cy:   10 + rng.Float64()*180,
			r:    2.0 + rng.Float64()*2.5,
			s:    80 + rng.Float64()*70,
			ang:  rng.Float64() * 2 * math.Pi,
			kind: i % 2,
		}
	}
	data := make([]uint8, w*h)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			fx, fy := float64(x)+shiftX, float64(y)+shiftY
			v := 128.0 + 45.0*math.Sin(fy*0.6+0.35*math.Sin(fx*0.18))
			for _, f := range feats {
				dx, dy := fx-f.cx, fy-f.cy
				d2 := dx*dx + dy*dy
				if d2 > 64*f.r*f.r {
					continue
				}
				g := math.Exp(-d2 / (2 * f.r * f.r))
				if f.kind == 0 {
					v += f.s * g
				} else {
					p := dx*math.Cos(f.ang) + dy*math.Sin(f.ang)
					v += f.s * math.Tanh(p/f.r) * g
				}
			}
			if v < 0 {
				v = 0
			} else if v > 255 {
				v = 255
			}
			data[y*w+x] = uint8(v)
		}
	}
	return &elanspi.Image{Width: w, Height: h, Data: data}
}

type emittedSignal struct {
	member string
	args   []any
}

func TestDeviceEnrollAndVerifyLifecycle(t *testing.T) {
	st := store.New(t.TempDir())
	sigCh := make(chan emittedSignal, 32)

	var currentSensor *mockSensor
	svc, err := NewService(nil, Config{
		Store:     st,
		Stages:    2,
		Threshold: 100,
		Factory: func() (Sensor, string, error) {
			return currentSensor, "Mock ELAN", nil
		},
	})
	if err != nil {
		t.Fatal(err)
	}
	svc.resolveUser = func(_ dbus.Sender, username string) (string, *dbus.Error) {
		if username == "" {
			return "nahomw", nil
		}
		return username, nil
	}
	svc.onEmit = func(member string, args ...any) {
		sigCh <- emittedSignal{member: member, args: args}
	}

	sender := dbus.Sender(":1.42")

	// Empty list returns NoEnrolledPrints.
	if _, derr := svc.dev.ListEnrolledFingers(sender, "nahomw"); derr == nil || derr.Name != errNoEnrolledPrints {
		t.Fatalf("expected %s, got %v", errNoEnrolledPrints, derr)
	}

	// Enroll 2 stages with 1 off-center retry in between.
	currentSensor = &mockSensor{
		swipes: []*elanspi.Image{
			synthSwipe(7, 0, 0),
			nil,
			synthSwipe(7, 2, 3),
		},
		errs: []error{nil, elanspi.ErrFingerNotCentered, nil},
	}

	if derr := svc.dev.Claim(sender, "nahomw"); derr != nil {
		t.Fatalf("Claim: %v", derr)
	}
	// Second sender must receive AlreadyInUse.
	if derr := svc.dev.Claim(dbus.Sender(":1.99"), "nahomw"); derr == nil || derr.Name != errAlreadyInUse {
		t.Fatalf("expected AlreadyInUse, got %v", derr)
	}

	if derr := svc.dev.EnrollStart(sender, "right-index-finger"); derr != nil {
		t.Fatalf("EnrollStart: %v", derr)
	}

	waitSignal := func(wantMember, wantResult string, wantDone bool) {
		t.Helper()
		timeout := time.After(5 * time.Second)
		for {
			select {
			case s := <-sigCh:
				if s.member != wantMember {
					continue
				}
				res, _ := s.args[0].(string)
				if wantMember == "VerifyFingerSelected" {
					if res == wantResult {
						return
					}
					continue
				}
				done, _ := s.args[1].(bool)
				if res == wantResult && done == wantDone {
					return
				}
			case <-timeout:
				t.Fatalf("timed out waiting for %s(%q, %v)", wantMember, wantResult, wantDone)
			}
		}
	}

	waitSignal("EnrollStatus", "enroll-stage-passed", false)
	waitSignal("EnrollStatus", "enroll-finger-not-centered", false)
	waitSignal("EnrollStatus", "enroll-completed", true)

	// fprintd-enroll calls EnrollStop after enroll-completed; must succeed.
	time.Sleep(15 * time.Millisecond)
	if derr := svc.dev.EnrollStop(sender); derr != nil {
		t.Fatalf("EnrollStop after completion failed: %v", derr)
	}
	if derr := svc.dev.Release(sender); derr != nil {
		t.Fatalf("Release: %v", derr)
	}
	if !currentSensor.closed {
		t.Fatal("expected sensor to close on Release")
	}

	// ListEnrolledFingers should now report right-index-finger.
	fingers, derr := svc.dev.ListEnrolledFingers(sender, "nahomw")
	if derr != nil || len(fingers) != 1 || fingers[0] != "right-index-finger" {
		t.Fatalf("ListEnrolledFingers = %v, err=%v", fingers, derr)
	}

	// Verify genuine match (with an off-center retry first).
	currentSensor = &mockSensor{
		swipes: []*elanspi.Image{nil, synthSwipe(7, 3, 5)},
		errs:   []error{elanspi.ErrFingerNotCentered, nil},
	}
	if derr := svc.dev.Claim(sender, "nahomw"); derr != nil {
		t.Fatalf("Claim verify: %v", derr)
	}
	if derr := svc.dev.VerifyStart(sender, "any"); derr != nil {
		t.Fatalf("VerifyStart: %v", derr)
	}
	waitSignal("VerifyFingerSelected", "right-index-finger", false)
	waitSignal("VerifyStatus", "verify-finger-not-centered", false)
	waitSignal("VerifyStatus", "verify-match", true)
	time.Sleep(15 * time.Millisecond)
	if derr := svc.dev.VerifyStop(sender); derr != nil {
		t.Fatalf("VerifyStop after match failed: %v", derr)
	}
	if derr := svc.dev.Release(sender); derr != nil {
		t.Fatalf("Release verify: %v", derr)
	}

	// Verify impostor rejection.
	currentSensor = &mockSensor{
		swipes: []*elanspi.Image{synthSwipe(999, 0, 0)},
	}
	if derr := svc.dev.Claim(sender, "nahomw"); derr != nil {
		t.Fatalf("Claim impostor: %v", derr)
	}
	if derr := svc.dev.VerifyStart(sender, "any"); derr != nil {
		t.Fatalf("VerifyStart impostor: %v", derr)
	}
	waitSignal("VerifyStatus", "verify-no-match", true)

	// Simulate abrupt client disconnect (like pam_fprintd abort on password unlock).
	svc.dev.releaseIfOwner(sender)
	if !currentSensor.closed {
		t.Fatal("expected auto-release on disconnect to close sensor")
	}
}
