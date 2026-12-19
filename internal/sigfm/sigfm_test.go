package sigfm

import (
	"math"
	"math/rand"
	"testing"
)

// makeSyntheticFingerprint generates a realistic 120x220 synthetic fingerprint
// strip with sharp ridge endings, bifurcations, and pores driven by seed, plus
// an optional translation (shiftX, shiftY), rotation (rotDeg), and sensor noise.
func makeSyntheticFingerprint(seed int64, shiftX, shiftY, rotDeg, noiseAmp float64) []uint8 {
	const w, h = 120, 220
	rng := rand.New(rand.NewSource(seed))

	type feature struct {
		cx, cy, r, strength float64
		kind                int // 0=pore/dot, 1=ridge-ending/bifurcation dipole
		ang                 float64
	}
	feats := make([]feature, 90)
	for i := range feats {
		feats[i] = feature{
			cx:       10 + rng.Float64()*100,
			cy:       10 + rng.Float64()*200,
			r:        1.8 + rng.Float64()*2.8,
			strength: 75 + rng.Float64()*80,
			kind:     i % 2,
			ang:      rng.Float64() * 2 * math.Pi,
		}
	}
	freq := 0.55 + rng.Float64()*0.15
	baseAng := (rng.Float64() - 0.5) * 0.5
	ca, sa := math.Cos(baseAng), math.Sin(baseAng)

	rad := rotDeg * math.Pi / 180.0
	rc, rs := math.Cos(rad), math.Sin(rad)

	noiseRng := rand.New(rand.NewSource(int64(shiftX*1000+shiftY*37+rotDeg*13) + 999))
	out := make([]uint8, w*h)
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			// Apply shift & rotation around image center.
			ox := float64(x) - float64(w)/2.0
			oy := float64(y) - float64(h)/2.0
			fx := ox*rc - oy*rs + float64(w)/2.0 + shiftX
			fy := ox*rs + oy*rc + float64(h)/2.0 + shiftY

			rx := fx*ca - fy*sa
			ry := fx*sa + fy*ca

			val := 128.0 + 48.0*math.Sin(ry*freq+0.4*math.Sin(rx*0.16))
			for _, f := range feats {
				dx := fx - f.cx
				dy := fy - f.cy
				d2 := dx*dx + dy*dy
				if d2 > 64*f.r*f.r {
					continue
				}
				inv2 := 1.0 / (2.0 * f.r * f.r)
				if f.kind == 0 {
					val += f.strength * math.Exp(-d2*inv2)
				} else {
					// Sharp asymmetric ridge ending / bifurcation feature.
					proj := dx*math.Cos(f.ang) + dy*math.Sin(f.ang)
					val += f.strength * math.Tanh(proj/f.r) * math.Exp(-d2*inv2)
				}
			}
			val += noiseRng.NormFloat64() * noiseAmp
			if val < 0 {
				val = 0
			} else if val > 255 {
				val = 255
			}
			out[y*w+x] = uint8(val)
		}
	}
	return out
}

func TestSIGFMGenuineVsImpostor(t *testing.T) {
	fingerA1 := makeSyntheticFingerprint(42, 0, 0, 0, 3.0)
	fingerA2 := makeSyntheticFingerprint(42, 4.5, 7.2, 6.0, 4.0) // same finger, shifted + rotated + noisy
	fingerB := makeSyntheticFingerprint(1337, 0, 0, 0, 3.0)      // completely different finger

	tplA1 := Extract(fingerA1, 120, 220)
	tplA2 := Extract(fingerA2, 120, 220)
	tplB := Extract(fingerB, 120, 220)

	if len(tplA1.Keypoints) < 20 || len(tplA2.Keypoints) < 20 || len(tplB.Keypoints) < 20 {
		t.Fatalf("too few keypoints extracted: A1=%d A2=%d B=%d",
			len(tplA1.Keypoints), len(tplA2.Keypoints), len(tplB.Keypoints))
	}

	genuine := MatchScore(tplA2, tplA1)
	impostor := MatchScore(tplB, tplA1)
	t.Logf("keypoints: A1=%d A2=%d B=%d | genuine=%d impostor=%d",
		len(tplA1.Keypoints), len(tplA2.Keypoints), len(tplB.Keypoints), genuine, impostor)

	if genuine < DefaultThreshold {
		t.Fatalf("expected genuine score >= %d, got %d", DefaultThreshold, genuine)
	}
	if impostor >= DefaultThreshold {
		t.Fatalf("expected impostor score < %d, got %d", DefaultThreshold, impostor)
	}
	if genuine <= impostor*10 {
		t.Fatalf("insufficient separation between genuine (%d) and impostor (%d)", genuine, impostor)
	}

	// Verify binary serialization round-trip preserves exact match score.
	blob, err := tplA1.MarshalBinary()
	if err != nil {
		t.Fatalf("MarshalBinary: %v", err)
	}
	rt, err := UnmarshalBinary(blob)
	if err != nil {
		t.Fatalf("UnmarshalBinary: %v", err)
	}
	if got := MatchScore(tplA2, rt); got != genuine {
		t.Fatalf("score after binary round-trip = %d, want %d", got, genuine)
	}

	// Verify 180-degree rotation still matches cleanly via rigid consensus.
	fingerA180 := makeSyntheticFingerprint(42, 0, 0, 180.0, 3.0)
	tplA180 := Extract(fingerA180, 120, 220)
	st180 := MatchScoreDetailed(tplA180, tplA1)
	t.Logf("180-deg rotation: inliers=%d sigfm=%d score=%d", st180.RigidInliers, st180.SIGFMScore, st180.Score)
	if st180.Score < DefaultThreshold || st180.RigidInliers < minRigidInliers {
		t.Fatalf("180-deg rotation failed to match: %+v", st180)
	}
}
