package store

import (
	"bytes"
	"encoding/binary"
	"errors"
	"fmt"
	"os"
	"path/filepath"
	"regexp"
	"sort"
	"strings"

	"github.com/NWGKGIT/elan-spi-fprintd/internal/sigfm"
)

const DefaultBaseDir = "/var/lib/elan-spi-fprintd"

// ValidFingers matches the freedesktop fprintd finger naming specification.
var ValidFingers = []string{
	"left-thumb",
	"left-index-finger",
	"left-middle-finger",
	"left-ring-finger",
	"left-little-finger",
	"right-thumb",
	"right-index-finger",
	"right-middle-finger",
	"right-ring-finger",
	"right-little-finger",
}

var validFingerSet = func() map[string]struct{} {
	m := make(map[string]struct{}, len(ValidFingers))
	for _, f := range ValidFingers {
		m[f] = struct{}{}
	}
	return m
}()

var validUserRe = regexp.MustCompile(`^[a-zA-Z0-9_.-]{1,64}$`)

// IsValidFinger reports whether name is a standard fprintd finger identifier.
func IsValidFinger(name string) bool {
	_, ok := validFingerSet[name]
	return ok
}

// IsValidUsername guards against path traversal in usernames.
func IsValidUsername(user string) bool {
	if user == "" || user == "." || user == ".." || strings.Contains(user, "..") {
		return false
	}
	return validUserRe.MatchString(user)
}

// Store persists enrolled fingerprint template sets on disk with root-only permissions.
type Store struct {
	baseDir string
}

// New opens (or initializes) a template store rooted at baseDir.
func New(baseDir string) *Store {
	if baseDir == "" {
		baseDir = DefaultBaseDir
	}
	return &Store{baseDir: baseDir}
}

func (s *Store) userDir(user string) (string, error) {
	if !IsValidUsername(user) {
		return "", fmt.Errorf("invalid username %q", user)
	}
	return filepath.Join(s.baseDir, user), nil
}

func (s *Store) fingerPath(user, finger string) (string, error) {
	if !IsValidFinger(finger) {
		return "", fmt.Errorf("invalid finger name %q", finger)
	}
	dir, err := s.userDir(user)
	if err != nil {
		return "", err
	}
	return filepath.Join(dir, finger+".efp"), nil
}

const fileMagic = "EFP1"

// SaveFinger atomically stores all enrolled templates for user/finger.
func (s *Store) SaveFinger(user, finger string, templates []*sigfm.Template) error {
	if len(templates) == 0 {
		return errors.New("cannot save empty template set")
	}
	path, err := s.fingerPath(user, finger)
	if err != nil {
		return err
	}
	if err := os.MkdirAll(filepath.Dir(path), 0700); err != nil {
		return fmt.Errorf("creating template dir: %w", err)
	}

	var buf bytes.Buffer
	buf.WriteString(fileMagic)
	_ = binary.Write(&buf, binary.LittleEndian, uint32(len(templates)))
	for _, tpl := range templates {
		raw, err := tpl.MarshalBinary()
		if err != nil {
			return err
		}
		_ = binary.Write(&buf, binary.LittleEndian, uint32(len(raw)))
		buf.Write(raw)
	}

	tmp := path + ".tmp"
	if err := os.WriteFile(tmp, buf.Bytes(), 0600); err != nil {
		return fmt.Errorf("writing template temp file: %w", err)
	}
	if err := os.Rename(tmp, path); err != nil {
		_ = os.Remove(tmp)
		return fmt.Errorf("committing template file: %w", err)
	}
	return nil
}

// LoadFinger loads all enrolled templates for a given user/finger.
func (s *Store) LoadFinger(user, finger string) ([]*sigfm.Template, error) {
	path, err := s.fingerPath(user, finger)
	if err != nil {
		return nil, err
	}
	raw, err := os.ReadFile(path)
	if err != nil {
		return nil, err
	}
	r := bytes.NewReader(raw)
	var magic [4]byte
	if _, err := r.Read(magic[:]); err != nil || string(magic[:]) != fileMagic {
		return nil, fmt.Errorf("%s: invalid template file magic", path)
	}
	var count uint32
	if err := binary.Read(r, binary.LittleEndian, &count); err != nil {
		return nil, err
	}
	if count == 0 || count > 64 {
		return nil, fmt.Errorf("%s: invalid template count %d", path, count)
	}
	out := make([]*sigfm.Template, count)
	for i := uint32(0); i < count; i++ {
		var sz uint32
		if err := binary.Read(r, binary.LittleEndian, &sz); err != nil {
			return nil, err
		}
		if sz > 16*1024*1024 {
			return nil, fmt.Errorf("%s: template blob too large (%d bytes)", path, sz)
		}
		blob := make([]byte, sz)
		if _, err := r.Read(blob); err != nil {
			return nil, err
		}
		tpl, err := sigfm.UnmarshalBinary(blob)
		if err != nil {
			return nil, err
		}
		out[i] = tpl
	}
	return out, nil
}

// ListFingers returns the sorted list of enrolled fingers for user.
func (s *Store) ListFingers(user string) ([]string, error) {
	dir, err := s.userDir(user)
	if err != nil {
		return nil, err
	}
	entries, err := os.ReadDir(dir)
	if err != nil {
		if os.IsNotExist(err) {
			return nil, nil
		}
		return nil, err
	}
	var fingers []string
	for _, e := range entries {
		if e.IsDir() || !strings.HasSuffix(e.Name(), ".efp") {
			continue
		}
		name := strings.TrimSuffix(e.Name(), ".efp")
		if IsValidFinger(name) {
			fingers = append(fingers, name)
		}
	}
	sort.Strings(fingers)
	return fingers, nil
}

// DeleteFinger removes a single enrolled finger for user.
func (s *Store) DeleteFinger(user, finger string) error {
	path, err := s.fingerPath(user, finger)
	if err != nil {
		return err
	}
	if err := os.Remove(path); err != nil && !os.IsNotExist(err) {
		return err
	}
	return nil
}

// DeleteAll removes all enrolled fingerprints for user.
func (s *Store) DeleteAll(user string) error {
	dir, err := s.userDir(user)
	if err != nil {
		return err
	}
	if err := os.RemoveAll(dir); err != nil && !os.IsNotExist(err) {
		return err
	}
	return nil
}
