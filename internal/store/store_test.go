package store

import (
	"testing"

	"github.com/NWGKGIT/elan-spi-fprintd/internal/sigfm"
)

func TestStoreSaveLoadListDelete(t *testing.T) {
	st := New(t.TempDir())

	tpls := []*sigfm.Template{
		{Keypoints: []sigfm.Keypoint{{X: 12.5, Y: 34.0, Descriptor: [128]uint8{1, 2, 3}}}},
		{Keypoints: []sigfm.Keypoint{{X: 56.0, Y: 78.5, Descriptor: [128]uint8{9, 8, 7}}}},
	}

	if err := st.SaveFinger("nahomw", "right-index-finger", tpls); err != nil {
		t.Fatalf("SaveFinger: %v", err)
	}

	fingers, err := st.ListFingers("nahomw")
	if err != nil || len(fingers) != 1 || fingers[0] != "right-index-finger" {
		t.Fatalf("ListFingers = %v, err=%v", fingers, err)
	}

	loaded, err := st.LoadFinger("nahomw", "right-index-finger")
	if err != nil || len(loaded) != 2 {
		t.Fatalf("LoadFinger len=%d err=%v", len(loaded), err)
	}
	if loaded[1].Keypoints[0].X != 56.0 || loaded[1].Keypoints[0].Descriptor[0] != 9 {
		t.Fatalf("unexpected loaded keypoint: %+v", loaded[1].Keypoints[0])
	}

	// Reject traversal attempts.
	if err := st.SaveFinger("../root", "right-index-finger", tpls); err == nil {
		t.Fatal("expected invalid username error")
	}
	if err := st.SaveFinger("nahomw", "../evil", tpls); err == nil {
		t.Fatal("expected invalid finger error")
	}

	if err := st.DeleteFinger("nahomw", "right-index-finger"); err != nil {
		t.Fatalf("DeleteFinger: %v", err)
	}
	fingers, _ = st.ListFingers("nahomw")
	if len(fingers) != 0 {
		t.Fatalf("expected empty list after delete, got %v", fingers)
	}
}
