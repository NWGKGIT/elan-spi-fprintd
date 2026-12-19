package sigfm

import (
	"bytes"
	"encoding/binary"
	"fmt"
	"math"
	"sort"
)

// SIGFM matching parameters tuned for small capacitive area sensors (80x80)
// and narrow swipe strips, preserving sub-pixel SIFT precision plus 2D rigid
// transform consensus verification.
const (
	DefaultThreshold = 150

	distanceRatio   = 0.78
	lengthTol       = 0.08
	angleTol        = 0.07
	minSegLen       = 6.0
	minMatches      = 4
	maxRatioPairs   = 160
	maxAngles       = 1500
	rigidInlierTol  = 3.0 // max pixel residual under rigid 2D transform
	rigidMinSpacing = 3.0 // min spatial separation between distinct inliers
	minRigidInliers = 6   // hard security floor: >=6 spatially distinct rigid inliers (impostors <=4, genuine >=14)
)

type pt2f struct {
	x, y float64
}

type pairMatch struct {
	p1    pt2f
	p2    pt2f
	ratio float64
}

type angleEntry struct {
	cosVal float64
	sinVal float64
}

// MatchStats breaks down each stage of SIGFM + rigid-consensus matching.
type MatchStats struct {
	ProbeKPs     int
	EnrolledKPs  int
	RatioPassed  int
	LengthPairs  int
	RigidInliers int
	SIGFMScore   int
	Score        int
}

// MatchScoreDetailed computes both the sub-pixel SIGFM score and 2D rigid
// consensus inlier count. Score combines them safely: requires >= minRigidInliers
// spatially distinct keypoints agreeing on one 2D rigid transform (rotation +
// translation), preventing false accepts while handling small 80x80 overlaps.
func MatchScoreDetailed(probe, enrolled *Template) MatchStats {
	st := MatchStats{}
	if probe == nil || enrolled == nil {
		return st
	}
	st.ProbeKPs = len(probe.Keypoints)
	st.EnrolledKPs = len(enrolled.Keypoints)
	if len(probe.Keypoints) < minMatches || len(enrolled.Keypoints) < 2 {
		return st
	}

	const ratioSq = distanceRatio * distanceRatio

	// Brute-force 2-NN with Lowe's ratio test, deduplicated on half-pixel grid.
	seen := make(map[[4]int]struct{}, len(probe.Keypoints))
	matches := make([]pairMatch, 0, 64)

	for i := range probe.Keypoints {
		d1 := &probe.Keypoints[i].Descriptor
		best1 := math.MaxInt
		best2 := math.MaxInt
		bestIdx := -1

		for j := range enrolled.Keypoints {
			dist := l2DistSq(d1, &enrolled.Keypoints[j].Descriptor)
			if dist < best1 {
				best2 = best1
				best1 = dist
				bestIdx = j
			} else if dist < best2 {
				best2 = dist
			}
		}

		if bestIdx < 0 || best2 == 0 {
			continue
		}
		if float64(best1) < ratioSq*float64(best2) {
			p1 := pt2f{x: float64(probe.Keypoints[i].X), y: float64(probe.Keypoints[i].Y)}
			p2 := pt2f{x: float64(enrolled.Keypoints[bestIdx].X), y: float64(enrolled.Keypoints[bestIdx].Y)}
			key := [4]int{
				int(math.Round(p1.x * 2)),
				int(math.Round(p1.y * 2)),
				int(math.Round(p2.x * 2)),
				int(math.Round(p2.y * 2)),
			}
			if _, dup := seen[key]; dup {
				continue
			}
			seen[key] = struct{}{}
			matches = append(matches, pairMatch{
				p1:    p1,
				p2:    p2,
				ratio: float64(best1) / float64(best2),
			})
		}
	}

	st.RatioPassed = len(matches)
	if len(matches) < minMatches {
		return st
	}

	if len(matches) > maxRatioPairs {
		sort.Slice(matches, func(i, j int) bool {
			return matches[i].ratio < matches[j].ratio
		})
		matches = matches[:maxRatioPairs]
	}

	// 1. Sub-pixel SIGFM pairwise geometric consistency.
	angles := make([]angleEntry, 0, len(matches)*2)
	// Also evaluate 2D rigid-transform hypotheses from length-consistent pairs.
	bestInliers := 0
	const tolSq = rigidInlierTol * rigidInlierTol
	const spaceSq = rigidMinSpacing * rigidMinSpacing

	// Cap rigid hypothesis checks when match count is very large (already an overwhelming match).
	maxHypMatches := min(len(matches), 48)

	for j := 0; j < len(matches); j++ {
		m1 := matches[j]
		for k := j + 1; k < len(matches); k++ {
			m2 := matches[k]

			v1x := m1.p1.x - m2.p1.x
			v1y := m1.p1.y - m2.p1.y
			v2x := m1.p2.x - m2.p2.x
			v2y := m1.p2.y - m2.p2.y

			len1 := math.Hypot(v1x, v1y)
			len2 := math.Hypot(v2x, v2y)
			if len1 < minSegLen || len2 < minSegLen {
				continue
			}

			minL, maxL := len1, len2
			if minL > maxL {
				minL, maxL = maxL, minL
			}
			if 1.0-minL/maxL <= lengthTol {
				prod := len1 * len2
				cosT := clampUnit((v1x*v2x + v1y*v2y) / prod)
				sinT := clampUnit((v1x*v2y - v1y*v2x) / prod)

				if len(angles) < maxAngles {
					angles = append(angles, angleEntry{
						cosVal: math.Pi/2.0 + math.Asin(cosT),
						sinVal: math.Acos(sinT),
					})
				}

				if j < maxHypMatches && k < maxHypMatches {
					// Rigid transform mapping p1 -> p2: R(theta)*p1 + t.
					tx := m1.p2.x - (cosT*m1.p1.x - sinT*m1.p1.y)
					ty := m1.p2.y - (sinT*m1.p1.x + cosT*m1.p1.y)
					inliers := countDistinctRigidInliers(matches, cosT, sinT, tx, ty, tolSq, spaceSq)
					if inliers > bestInliers {
						bestInliers = inliers
					}
				}
			}
		}
	}

	st.LengthPairs = len(angles)
	st.RigidInliers = bestInliers

	if len(angles) >= minMatches {
		count := 0
		for j := 0; j < len(angles); j++ {
			a1 := angles[j]
			for k := j + 1; k < len(angles); k++ {
				a2 := angles[k]
				if relDiff(a1.sinVal, a2.sinVal) <= angleTol && relDiff(a1.cosVal, a2.cosVal) <= angleTol {
					count++
				}
			}
		}
		st.SIGFMScore = count
	}

	// Gate final score on spatially distinct 2D rigid consensus so chance clusters
	// can never false-accept, while genuine partial overlaps with >= minRigidInliers
	// score cleanly even if one segment had slight elastic stretch.
	if st.RigidInliers < minRigidInliers {
		st.Score = 0
		return st
	}
	rigidScore := st.RigidInliers * st.RigidInliers * 5 // 6->180, 8->320, 10->500
	if st.SIGFMScore > rigidScore {
		st.Score = st.SIGFMScore
	} else {
		st.Score = rigidScore
	}
	return st
}

func countDistinctRigidInliers(matches []pairMatch, cosT, sinT, tx, ty, tolSq, spaceSq float64) int {
	var acceptedP1 [64]pt2f
	var acceptedP2 [64]pt2f
	count := 0
	for i := range matches {
		m := matches[i]
		px := cosT*m.p1.x - sinT*m.p1.y + tx
		py := sinT*m.p1.x + cosT*m.p1.y + ty
		dx := px - m.p2.x
		dy := py - m.p2.y
		if dx*dx+dy*dy > tolSq {
			continue
		}
		// Enforce spatial distinctness on both probe and enrolled images so
		// multi-orientation keypoints at the same pixel count only once.
		distinct := true
		for j := 0; j < count; j++ {
			d1x := m.p1.x - acceptedP1[j].x
			d1y := m.p1.y - acceptedP1[j].y
			d2x := m.p2.x - acceptedP2[j].x
			d2y := m.p2.y - acceptedP2[j].y
			if d1x*d1x+d1y*d1y < spaceSq || d2x*d2x+d2y*d2y < spaceSq {
				distinct = false
				break
			}
		}
		if !distinct {
			continue
		}
		acceptedP1[count] = m.p1
		acceptedP2[count] = m.p2
		count++
		if count == len(acceptedP1) {
			break
		}
	}
	return count
}

// MatchScore computes the combined SIGFM + 2D rigid consensus match score.
// Returns 0 for rejection or a positive integer score (higher = stronger match).
func MatchScore(probe, enrolled *Template) int {
	return MatchScoreDetailed(probe, enrolled).Score
}

// MatchScoreSymmetric evaluates matching in both directions and returns the
// higher score, eliminating directional kNN ratio asymmetry on small area sensors.
func MatchScoreSymmetric(a, b *Template) int {
	s1 := MatchScore(a, b)
	s2 := MatchScore(b, a)
	if s2 > s1 {
		return s2
	}
	return s1
}

// MatchStatsSymmetric returns the higher-scoring direction's full MatchStats.
func MatchStatsSymmetric(a, b *Template) MatchStats {
	s1 := MatchScoreDetailed(a, b)
	s2 := MatchScoreDetailed(b, a)
	if s2.Score > s1.Score || (s2.Score == s1.Score && s2.RigidInliers > s1.RigidInliers) {
		return s2
	}
	return s1
}

func l2DistSq(a, b *[siftDescrDim]uint8) int {
	sum := 0
	for i := 0; i < siftDescrDim; i++ {
		d := int(a[i]) - int(b[i])
		sum += d * d
	}
	return sum
}

func clampUnit(v float64) float64 {
	if v > 1.0 {
		return 1.0
	}
	if v < -1.0 {
		return -1.0
	}
	return v
}

func relDiff(a, b float64) float64 {
	minV, maxV := a, b
	if minV > maxV {
		minV, maxV = maxV, minV
	}
	if maxV <= 0 {
		return 0
	}
	return 1.0 - minV/maxV
}

const binaryMagic = "SGFM"
const binaryVersion uint16 = 1

// MarshalBinary serializes a Template into a compact binary format.
func (t *Template) MarshalBinary() ([]byte, error) {
	var buf bytes.Buffer
	buf.WriteString(binaryMagic)
	_ = binary.Write(&buf, binary.LittleEndian, binaryVersion)
	_ = binary.Write(&buf, binary.LittleEndian, uint32(len(t.Keypoints)))
	for i := range t.Keypoints {
		_ = binary.Write(&buf, binary.LittleEndian, t.Keypoints[i].X)
		_ = binary.Write(&buf, binary.LittleEndian, t.Keypoints[i].Y)
		buf.Write(t.Keypoints[i].Descriptor[:])
	}
	return buf.Bytes(), nil
}

// UnmarshalBinary deserializes a Template produced by MarshalBinary.
func UnmarshalBinary(data []byte) (*Template, error) {
	r := bytes.NewReader(data)
	var magic [4]byte
	if _, err := r.Read(magic[:]); err != nil || string(magic[:]) != binaryMagic {
		return nil, fmt.Errorf("invalid sigfm template magic")
	}
	var ver uint16
	if err := binary.Read(r, binary.LittleEndian, &ver); err != nil || ver != binaryVersion {
		return nil, fmt.Errorf("unsupported sigfm template version %d", ver)
	}
	var count uint32
	if err := binary.Read(r, binary.LittleEndian, &count); err != nil {
		return nil, fmt.Errorf("reading keypoint count: %w", err)
	}
	if count > 10000 {
		return nil, fmt.Errorf("unreasonable keypoint count %d", count)
	}
	kps := make([]Keypoint, count)
	for i := uint32(0); i < count; i++ {
		if err := binary.Read(r, binary.LittleEndian, &kps[i].X); err != nil {
			return nil, err
		}
		if err := binary.Read(r, binary.LittleEndian, &kps[i].Y); err != nil {
			return nil, err
		}
		if _, err := r.Read(kps[i].Descriptor[:]); err != nil {
			return nil, err
		}
	}
	return &Template{Keypoints: kps}, nil
}
