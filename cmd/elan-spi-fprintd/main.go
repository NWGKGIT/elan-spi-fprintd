package main

import (
	"context"
	"errors"
	"flag"
	"fmt"
	"log"
	"os"
	"os/signal"
	"os/user"
	"path/filepath"
	"sort"
	"syscall"
	"time"

	"github.com/NWGKGIT/elan-spi-fprintd/internal/elanspi"
	"github.com/NWGKGIT/elan-spi-fprintd/internal/fprintd"
	"github.com/NWGKGIT/elan-spi-fprintd/internal/hw"
	"github.com/NWGKGIT/elan-spi-fprintd/internal/sigfm"
	"github.com/NWGKGIT/elan-spi-fprintd/internal/store"
	"github.com/NWGKGIT/elan-spi-fprintd/internal/transport"
	"github.com/godbus/dbus/v5"
)

func main() {
	if len(os.Args) < 2 {
		usage()
		os.Exit(2)
	}

	cmd := os.Args[1]
	args := os.Args[2:]

	var err error
	switch cmd {
	case "probe":
		err = cmdProbe(args)
	case "capture":
		err = cmdCapture(args)
	case "benchmark":
		err = cmdBenchmark(args)
	case "selftest":
		err = cmdSelfTest(args)
	case "enroll":
		err = cmdEnroll(args)
	case "verify":
		err = cmdVerify(args)
	case "list":
		err = cmdList(args)
	case "delete":
		err = cmdDelete(args)
	case "daemon":
		err = cmdDaemon(args)
	case "-h", "--help", "help":
		usage()
		return
	default:
		fmt.Fprintf(os.Stderr, "unknown command: %s\n\n", cmd)
		usage()
		os.Exit(2)
	}

	if err != nil {
		fmt.Fprintf(os.Stderr, "error: %v\n", err)
		os.Exit(1)
	}
}

func usage() {
	fmt.Fprintf(os.Stderr, `elan-spi-fprintd - Pure-Go driver and net.reactivated.Fprint daemon for ELAN SPI sensors

Usage:
  elan-spi-fprintd probe [--reset]                  Safely inspect sysfs and identify sensor IC
  elan-spi-fprintd capture -o <file.pgm>            Capture one stitched fingerprint swipe to PGM
  elan-spi-fprintd benchmark --genuine <dir> --impostor <dir>
                                                    Evaluate genuine vs impostor SIGFM scores offline
  elan-spi-fprintd selftest [--genuine 4] [--impostor 2] [--threshold 100]
                                                    Live hardware calibration + genuine/impostor check
  elan-spi-fprintd enroll [--user U] [--finger F] [--stages 7] [--store-dir D]
  elan-spi-fprintd verify [--user U] [--finger any] [--threshold 100] [--store-dir D]
  elan-spi-fprintd list   [--user U] [--store-dir D]
  elan-spi-fprintd delete [--user U] [--finger F | --all] [--store-dir D]
  elan-spi-fprintd daemon [--threshold 100] [--stages 7] [--store-dir /var/lib/elan-spi-fprintd]
`)
}

func openHardwareDriver() (*elanspi.Driver, *hw.DeviceInfo, error) {
	info, err := hw.Discover()
	if err != nil {
		return nil, nil, err
	}
	if err := info.ReadyForIO(); err != nil {
		return nil, info, err
	}
	spi, err := transport.OpenSPI(info.SPIDevPath, info.SpidevBufsiz)
	if err != nil {
		return nil, info, err
	}
	hid := transport.NewLinuxHID(info.HIDDevPath)
	return elanspi.NewDriver(spi, hid, info.Rotation), info, nil
}

func cmdProbe(args []string) error {
	fs := flag.NewFlagSet("probe", flag.ExitOnError)
	doReset := fs.Bool("reset", true, "issue HID 0x0E + SW 0x31 reset before reading sensor ID")
	doCalib := fs.Bool("calibrate", false, "also run HV/legacy calibration and background capture (keep finger off sensor)")
	_ = fs.Parse(args)

	info, err := hw.Discover()
	if err != nil {
		return err
	}

	fmt.Printf("ACPI SPI sensor : %s (%s)\n", info.SPIDeviceName, info.ACPIID)
	fmt.Printf("SPI driver/node : driver=%q dev=%q (spidev bufsiz=%d)\n", info.SPIDriver, info.SPIDevPath, info.SpidevBufsiz)
	fmt.Printf("Companion HID   : %s (%04x:%04x %q, reset-report-0x0e=%v)\n",
		info.HIDDevPath, info.HIDVID, info.HIDPID, info.HIDName, info.HIDResetSupported)
	fmt.Printf("Rotation quirk  : %s\n", info.Rotation)

	if err := info.ReadyForIO(); err != nil {
		return err
	}

	spi, err := transport.OpenSPI(info.SPIDevPath, info.SpidevBufsiz)
	if err != nil {
		return err
	}
	defer spi.Close()
	hid := transport.NewLinuxHID(info.HIDDevPath)
	drv := elanspi.NewDriver(spi, hid, info.Rotation)

	ctx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
	defer cancel()

	res, err := drv.Probe(ctx, *doReset)
	if err != nil {
		return err
	}
	fmt.Printf("Initial status  : 0x%02x\n", res.InitialStatus)
	fmt.Printf("Raw registers   : height=%d width=%d reg17=0x%02x version=0x%02x\n",
		res.RawHeight, res.RawWidth, res.Reg17, res.RawVersion)
	if res.Recognized {
		fmt.Printf("Sensor IC       : %s (id=0x%02x, %dx%d, ic_version=%d, otp=%v)\n",
			res.Sensor.Name, res.Sensor.ID, res.Sensor.Width, res.Sensor.Height, res.Sensor.ICVersion, res.Sensor.IsOTP)
	} else {
		fmt.Printf("Sensor IC       : UNKNOWN (%dx%d, ic_version=%d)\n",
			res.Sensor.Width, res.Sensor.Height, res.Sensor.ICVersion)
	}
	if *doCalib {
		if err := drv.Init(ctx); err != nil {
			return fmt.Errorf("calibration test failed: %w", err)
		}
		cal := drv.Calibration()
		fmt.Printf("Calibration     : OK (gdac=0x%04x, bg_mean=%d)\n", cal.GDAC, cal.BGMean)
	}
	return nil
}

func cmdCapture(args []string) error {
	fs := flag.NewFlagSet("capture", flag.ExitOnError)
	outPath := fs.String("o", "capture.pgm", "output PGM file path")
	count := fs.Int("n", 1, "number of swipes to capture (appends _1.._N when > 1)")
	_ = fs.Parse(args)

	drv, info, err := openHardwareDriver()
	if err != nil {
		return err
	}
	defer drv.Close()

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	fmt.Printf("Initializing %s on %s...\n", info.ACPIID, info.SPIDevPath)
	if err := drv.Init(ctx); err != nil {
		return err
	}
	fmt.Printf("Ready (%s %dx%d, gdac=0x%04x, bg_mean=%d). Swipe slowly across the sensor.\n",
		drv.Sensor().Name, drv.Sensor().Width, drv.Sensor().Height,
		drv.Calibration().GDAC, drv.Calibration().BGMean)

	for i := 1; i <= *count; i++ {
		if *count > 1 {
			fmt.Printf("[%d/%d] Waiting for swipe...\n", i, *count)
		}
		var img *elanspi.Image
		for {
			img, err = drv.CaptureSwipe(ctx, func(ev elanspi.CaptureEvent) {
				if ev == elanspi.EventFingerPresent {
					fmt.Println("  -> finger detected, capturing...")
				}
			})
			if errors.Is(err, elanspi.ErrSwipeTooShort) {
				fmt.Println("  -> swipe too short, try swiping slower...")
				continue
			}
			if err != nil {
				return err
			}
			break
		}

		tpl := sigfm.Extract(img.Data, img.Width, img.Height)
		dest := *outPath
		if *count > 1 {
			ext := filepath.Ext(dest)
			base := dest[:len(dest)-len(ext)]
			dest = fmt.Sprintf("%s_%d%s", base, i, ext)
		}
		if err := elanspi.WritePGM(dest, img); err != nil {
			return err
		}
		fmt.Printf("  -> saved %s (%dx%d, keypoints=%d)\n", dest, img.Width, img.Height, len(tpl.Keypoints))
	}
	return nil
}

func cmdBenchmark(args []string) error {
	fs := flag.NewFlagSet("benchmark", flag.ExitOnError)
	genuineDir := fs.String("genuine", "", "directory of genuine .pgm captures (same finger)")
	impostorDir := fs.String("impostor", "", "directory of impostor .pgm captures (different finger)")
	threshold := fs.Int("threshold", sigfm.DefaultThreshold, "threshold to evaluate FAR/FRR")
	_ = fs.Parse(args)

	if *genuineDir == "" || *impostorDir == "" {
		return errors.New("both --genuine and --impostor directories are required")
	}

	genTpls, genNames, err := loadPGMTemplates(*genuineDir)
	if err != nil {
		return err
	}
	impTpls, impNames, err := loadPGMTemplates(*impostorDir)
	if err != nil {
		return err
	}
	if len(genTpls) < 2 || len(impTpls) < 1 {
		return fmt.Errorf("need >= 2 genuine (%d found) and >= 1 impostor (%d found) PGM files", len(genTpls), len(impTpls))
	}

	var genScores []int
	for i := 0; i < len(genTpls); i++ {
		for j := i + 1; j < len(genTpls); j++ {
			s := sigfm.MatchScore(genTpls[i], genTpls[j])
			genScores = append(genScores, s)
			fmt.Printf("GENUINE  %s vs %s : %d\n", genNames[i], genNames[j], s)
		}
	}

	var impScores []int
	for i := 0; i < len(impTpls); i++ {
		for j := 0; j < len(genTpls); j++ {
			s := sigfm.MatchScore(impTpls[i], genTpls[j])
			impScores = append(impScores, s)
			fmt.Printf("IMPOSTOR %s vs %s : %d\n", impNames[i], genNames[j], s)
		}
	}

	sort.Ints(genScores)
	sort.Ints(impScores)

	genAccepted := 0
	for _, s := range genScores {
		if s >= *threshold {
			genAccepted++
		}
	}
	impAccepted := 0
	for _, s := range impScores {
		if s >= *threshold {
			impAccepted++
		}
	}

	fmt.Printf("\n=== Summary (threshold=%d) ===\n", *threshold)
	fmt.Printf("Genuine  pairs (%d): min=%d median=%d max=%d | accept=%d/%d (%.1f%%)\n",
		len(genScores), genScores[0], genScores[len(genScores)/2], genScores[len(genScores)-1],
		genAccepted, len(genScores), 100*float64(genAccepted)/float64(len(genScores)))
	fmt.Printf("Impostor pairs (%d): min=%d median=%d max=%d | false-accept=%d/%d (%.1f%%)\n",
		len(impScores), impScores[0], impScores[len(impScores)/2], impScores[len(impScores)-1],
		impAccepted, len(impScores), 100*float64(impAccepted)/float64(len(impScores)))
	return nil
}

func cmdSelfTest(args []string) error {
	fs := flag.NewFlagSet("selftest", flag.ExitOnError)
	nGen := fs.Int("genuine", 4, "number of swipes with your primary finger")
	nImp := fs.Int("impostor", 2, "number of swipes with a different (impostor) finger")
	threshold := fs.Int("threshold", sigfm.DefaultThreshold, "SIGFM match threshold")
	_ = fs.Parse(args)

	drv, info, err := openHardwareDriver()
	if err != nil {
		return err
	}
	defer drv.Close()

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	fmt.Printf("Initializing %s on %s (keep finger OFF sensor)...\n", info.ACPIID, info.SPIDevPath)
	if err := drv.Init(ctx); err != nil {
		return err
	}
	cal := drv.Calibration()
	fmt.Printf("Calibrated %s (%dx%d): gdac=0x%04x, bg_mean=%d\n\n",
		cal.SensorName, drv.Sensor().Width, drv.Sensor().Height, cal.GDAC, cal.BGMean)

	captureN := func(label string, n int) ([]*sigfm.Template, error) {
		out := make([]*sigfm.Template, 0, n)
		for len(out) < n {
			fmt.Printf("[%s %d/%d] Swipe slowly across the sensor...\n", label, len(out)+1, n)
			img, err := drv.CaptureSwipe(ctx, func(ev elanspi.CaptureEvent) {
				if ev == elanspi.EventFingerPresent {
					fmt.Println("  -> finger detected...")
				}
			})
			if errors.Is(err, elanspi.ErrSwipeTooShort) {
				fmt.Println("  -> swipe too short, swipe slower...")
				continue
			}
			if err != nil {
				return nil, err
			}
			tpl := sigfm.Extract(img.Data, img.Width, img.Height)
			fmt.Printf("  -> captured %dx%d, keypoints=%d\n", img.Width, img.Height, len(tpl.Keypoints))
			out = append(out, tpl)
		}
		return out, nil
	}

	fmt.Printf("Phase 1: Swipe your PRIMARY finger %d times.\n", *nGen)
	gen, err := captureN("GENUINE", *nGen)
	if err != nil {
		return err
	}
	fmt.Printf("\nPhase 2: Now swipe a DIFFERENT finger %d times (impostor check).\n", *nImp)
	imp, err := captureN("IMPOSTOR", *nImp)
	if err != nil {
		return err
	}

	var genScores, impScores []int
	for i := 0; i < len(gen); i++ {
		for j := i + 1; j < len(gen); j++ {
			s := sigfm.MatchScore(gen[i], gen[j])
			genScores = append(genScores, s)
			fmt.Printf("GENUINE  #%d vs #%d : %d\n", i+1, j+1, s)
		}
	}
	for i := 0; i < len(imp); i++ {
		for j := 0; j < len(gen); j++ {
			s := sigfm.MatchScore(imp[i], gen[j])
			impScores = append(impScores, s)
			fmt.Printf("IMPOSTOR #%d vs GEN#%d : %d\n", i+1, j+1, s)
		}
	}

	sort.Ints(genScores)
	sort.Ints(impScores)
	genOK, impBad := 0, 0
	for _, s := range genScores {
		if s >= *threshold {
			genOK++
		}
	}
	for _, s := range impScores {
		if s >= *threshold {
			impBad++
		}
	}
	fmt.Printf("\n=== Live Self-Test Summary (threshold=%d) ===\n", *threshold)
	if len(genScores) > 0 {
		fmt.Printf("Genuine  pairs (%d): min=%d median=%d max=%d | pass=%d/%d\n",
			len(genScores), genScores[0], genScores[len(genScores)/2], genScores[len(genScores)-1], genOK, len(genScores))
	}
	if len(impScores) > 0 {
		fmt.Printf("Impostor pairs (%d): min=%d median=%d max=%d | false-accept=%d/%d\n",
			len(impScores), impScores[0], impScores[len(impScores)/2], impScores[len(impScores)-1], impBad, len(impScores))
	}
	return nil
}

func loadPGMTemplates(dir string) ([]*sigfm.Template, []string, error) {
	matches, err := filepath.Glob(filepath.Join(dir, "*.pgm"))
	if err != nil {
		return nil, nil, err
	}
	sort.Strings(matches)
	var tpls []*sigfm.Template
	var names []string
	for _, p := range matches {
		img, err := elanspi.ReadPGM(p)
		if err != nil {
			return nil, nil, err
		}
		tpl := sigfm.Extract(img.Data, img.Width, img.Height)
		fmt.Printf("Loaded %s (%dx%d, keypoints=%d)\n", filepath.Base(p), img.Width, img.Height, len(tpl.Keypoints))
		tpls = append(tpls, tpl)
		names = append(names, filepath.Base(p))
	}
	return tpls, names, nil
}

func defaultUser(flagUser string) (string, error) {
	if flagUser != "" {
		return flagUser, nil
	}
	if su := os.Getenv("SUDO_USER"); su != "" {
		return su, nil
	}
	u, err := user.Current()
	if err != nil {
		return "", err
	}
	return u.Username, nil
}

func cmdEnroll(args []string) error {
	fs := flag.NewFlagSet("enroll", flag.ExitOnError)
	userFlag := fs.String("user", "", "target username")
	finger := fs.String("finger", "right-index-finger", "fprintd finger name")
	stages := fs.Int("stages", fprintd.DefaultEnrollStages, "number of swipe captures")
	storeDir := fs.String("store-dir", store.DefaultBaseDir, "template storage directory")
	_ = fs.Parse(args)

	username, err := defaultUser(*userFlag)
	if err != nil {
		return err
	}
	if !store.IsValidFinger(*finger) {
		return fmt.Errorf("invalid finger name %q", *finger)
	}

	drv, _, err := openHardwareDriver()
	if err != nil {
		return err
	}
	defer drv.Close()

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	if err := drv.Init(ctx); err != nil {
		return err
	}

	fmt.Printf("Enrolling %s for user %s (%d swipes).\n", *finger, username, *stages)
	tpls := make([]*sigfm.Template, 0, *stages)
	for len(tpls) < *stages {
		fmt.Printf("[%d/%d] Swipe finger slowly across sensor...\n", len(tpls)+1, *stages)
		img, err := drv.CaptureSwipe(ctx, nil)
		if errors.Is(err, elanspi.ErrSwipeTooShort) {
			fmt.Println("  -> swipe too short, try again")
			continue
		}
		if err != nil {
			return err
		}
		tpl := sigfm.Extract(img.Data, img.Width, img.Height)
		if len(tpl.Keypoints) < fprintd.MinKeypoints {
			fmt.Printf("  -> low quality (%d keypoints), swipe again\n", len(tpl.Keypoints))
			continue
		}
		tpls = append(tpls, tpl)
		fmt.Printf("  -> captured stage %d/%d (%dx%d, %d keypoints)\n",
			len(tpls), *stages, img.Width, img.Height, len(tpl.Keypoints))
	}

	st := store.New(*storeDir)
	if err := st.SaveFinger(username, *finger, tpls); err != nil {
		return err
	}
	fmt.Printf("Enrolled %s for %s.\n", *finger, username)
	return nil
}

func cmdVerify(args []string) error {
	fs := flag.NewFlagSet("verify", flag.ExitOnError)
	userFlag := fs.String("user", "", "target username")
	finger := fs.String("finger", "any", "finger name or 'any'")
	threshold := fs.Int("threshold", sigfm.DefaultThreshold, "SIGFM match threshold")
	storeDir := fs.String("store-dir", store.DefaultBaseDir, "template storage directory")
	_ = fs.Parse(args)

	username, err := defaultUser(*userFlag)
	if err != nil {
		return err
	}
	st := store.New(*storeDir)
	var fingers []string
	if *finger == "any" {
		fingers, err = st.ListFingers(username)
		if err != nil {
			return err
		}
	} else {
		fingers = []string{*finger}
	}
	if len(fingers) == 0 {
		return fmt.Errorf("no fingerprints enrolled for %s", username)
	}

	enrolled := make(map[string][]*sigfm.Template)
	for _, f := range fingers {
		tpls, err := st.LoadFinger(username, f)
		if err != nil {
			return err
		}
		enrolled[f] = tpls
	}

	drv, _, err := openHardwareDriver()
	if err != nil {
		return err
	}
	defer drv.Close()

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	if err := drv.Init(ctx); err != nil {
		return err
	}

	fmt.Println("Swipe finger across sensor to verify...")
	for {
		img, err := drv.CaptureSwipe(ctx, nil)
		if errors.Is(err, elanspi.ErrSwipeTooShort) {
			fmt.Println("  -> swipe too short, try again")
			continue
		}
		if err != nil {
			return err
		}
		probe := sigfm.Extract(img.Data, img.Width, img.Height)
		bestScore := 0
		bestFinger := ""
		for f, tpls := range enrolled {
			for _, tpl := range tpls {
				s := sigfm.MatchScore(probe, tpl)
				if s > bestScore {
					bestScore = s
					bestFinger = f
				}
			}
		}
		fmt.Printf("Result: score=%d threshold=%d best_finger=%s keypoints=%d\n",
			bestScore, *threshold, bestFinger, len(probe.Keypoints))
		if bestScore >= *threshold {
			fmt.Println("VERIFY-MATCH")
			return nil
		}
		return errors.New("verify-no-match")
	}
}

func cmdList(args []string) error {
	fs := flag.NewFlagSet("list", flag.ExitOnError)
	userFlag := fs.String("user", "", "target username")
	storeDir := fs.String("store-dir", store.DefaultBaseDir, "template storage directory")
	_ = fs.Parse(args)

	username, err := defaultUser(*userFlag)
	if err != nil {
		return err
	}
	fingers, err := store.New(*storeDir).ListFingers(username)
	if err != nil {
		return err
	}
	if len(fingers) == 0 {
		fmt.Printf("User %s has no fingers enrolled.\n", username)
		return nil
	}
	fmt.Printf("Enrolled fingers for %s:\n", username)
	for i, f := range fingers {
		fmt.Printf(" - #%d: %s\n", i, f)
	}
	return nil
}

func cmdDelete(args []string) error {
	fs := flag.NewFlagSet("delete", flag.ExitOnError)
	userFlag := fs.String("user", "", "target username")
	finger := fs.String("finger", "", "finger name to delete")
	all := fs.Bool("all", false, "delete all enrolled fingers for user")
	storeDir := fs.String("store-dir", store.DefaultBaseDir, "template storage directory")
	_ = fs.Parse(args)

	username, err := defaultUser(*userFlag)
	if err != nil {
		return err
	}
	st := store.New(*storeDir)
	if *all {
		return st.DeleteAll(username)
	}
	if *finger == "" {
		return errors.New("specify --finger <name> or --all")
	}
	return st.DeleteFinger(username, *finger)
}

func cmdDaemon(args []string) error {
	fs := flag.NewFlagSet("daemon", flag.ExitOnError)
	threshold := fs.Int("threshold", sigfm.DefaultThreshold, "SIGFM match threshold")
	stages := fs.Int("stages", fprintd.DefaultEnrollStages, "number of enrollment stages")
	storeDir := fs.String("store-dir", store.DefaultBaseDir, "template storage directory")
	_ = fs.Parse(args)

	info, err := hw.Discover()
	if err != nil {
		return fmt.Errorf("hardware discovery failed: %w", err)
	}
	if err := info.ReadyForIO(); err != nil {
		return fmt.Errorf("hardware not ready: %w", err)
	}

	conn, err := dbus.ConnectSystemBus()
	if err != nil {
		return fmt.Errorf("connecting to system D-Bus: %w", err)
	}
	defer conn.Close()

	factory := func() (fprintd.Sensor, string, error) {
		drv, devInfo, err := openHardwareDriver()
		if err != nil {
			return nil, "", err
		}
		name := fmt.Sprintf("ELAN SPI Fingerprint Sensor (%s %04x:%04x)",
			devInfo.ACPIID, devInfo.HIDVID, devInfo.HIDPID)
		return drv, name, nil
	}

	svc, err := fprintd.NewService(conn, fprintd.Config{
		Store:     store.New(*storeDir),
		Factory:   factory,
		Threshold: *threshold,
		Stages:    *stages,
		DevName: fmt.Sprintf("ELAN SPI Fingerprint Sensor (%s %04x:%04x)",
			info.ACPIID, info.HIDVID, info.HIDPID),
	})
	if err != nil {
		return err
	}
	if err := svc.Export(); err != nil {
		return err
	}
	defer svc.Close()

	log.Printf("elan-spi-fprintd: listening on system D-Bus as %s (sensor=%s, spidev=%s, hid=%s, threshold=%d)",
		fprintd.BusName, info.ACPIID, info.SPIDevPath, info.HIDDevPath, *threshold)

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()
	<-ctx.Done()
	log.Println("elan-spi-fprintd: shutting down cleanly")
	return nil
}
