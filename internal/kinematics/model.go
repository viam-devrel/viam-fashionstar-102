// Package kinematics holds the Star Arm 102 kinematic model.
//
// The single source of truth is stararm102.urdf, a 6-DoF cut of Fashion Star's official
// stararm102_description.urdf (the mimic handle finger is removed and the handle pivot becomes
// the fixed "tool" frame). stararm102.json is GENERATED from it by cmd/genkinematics: rdk's own
// URDF converter produces the SVA link/joint tree, and an axis-aligned bounding box computed
// from each link's STL mesh is attached as that link's collision geometry. The module embeds and
// serves the JSON because, unlike a raw URDF, SVA JSON carries primitive geometry across the
// module/viam-server boundary without shipping the meshes.
package kinematics

import (
	"bytes"
	"embed"
	"encoding/binary"
	"encoding/json"
	"fmt"
	"math"
	"sort"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"
)

// ModelName is the default kinematic model name.
const ModelName = "stararm102"

// DoF is the number of actuated joints in the model.
const DoF = 6

// URDF is the 6-DoF URDF the JSON model is generated from.
//
//go:embed stararm102.urdf
var URDF []byte

// JSON is the generated SVA kinematics file served to viam-server.
//
//go:embed stararm102.json
var JSON []byte

//go:embed meshes/*.stl
var meshFS embed.FS

// LinkNames are the frames that carry collision geometry, in base-to-tool order.
var LinkNames = []string{"base_link", "link1", "link2", "link3", "link4", "link5", "link6", "tool"}

// JointNames are the actuated joints in base-to-tool order; index i drives servo i.
var JointNames = []string{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"}

// zeroEdgeMarginDeg widens the URDF's default limits that sit at exactly 0 (joint2's min, joint3's
// max: the folded rest pose). The servos' zeros are a few degrees off, so a resting arm reads
// past them (joint2 at -0.2..-2.6 on the bench), and viam-server's planner finds no IK from a
// start state outside the served limits.
const zeroEdgeMarginDeg = 5.0

// ModelWithLimits builds the kinematic model from the embedded JSON, with the joints'
// [min, max] limits (degrees, base-to-tool order) replaced by limitsDeg. nil keeps the embedded
// limits, with their zero edges widened by zeroEdgeMarginDeg. An empty name means ModelName.
func ModelWithLimits(name string, limitsDeg [][2]float64) (referenceframe.Model, error) {
	if name == "" {
		name = ModelName
	}
	cfg := &referenceframe.ModelConfigJSON{
		OriginalFile: &referenceframe.ModelFile{Bytes: JSON, Extension: "json"},
	}
	if err := json.Unmarshal(JSON, cfg); err != nil {
		return nil, fmt.Errorf("unmarshal embedded kinematics: %w", err)
	}
	if limitsDeg != nil {
		if len(limitsDeg) != len(cfg.Joints) {
			return nil, fmt.Errorf("expected %d joint limits, got %d", len(cfg.Joints), len(limitsDeg))
		}
		for i := range cfg.Joints {
			cfg.Joints[i].Min, cfg.Joints[i].Max = limitsDeg[i][0], limitsDeg[i][1]
		}
	} else {
		for i := range cfg.Joints {
			if cfg.Joints[i].Min == 0 {
				cfg.Joints[i].Min = -zeroEdgeMarginDeg
			}
			if cfg.Joints[i].Max == 0 {
				cfg.Joints[i].Max = zeroEdgeMarginDeg
			}
		}
	}
	// The embedded bytes no longer describe the model; re-serialize so viam-server sees the
	// same limits the module enforces.
	b, err := json.Marshal(cfg)
	if err != nil {
		return nil, err
	}
	cfg.OriginalFile = &referenceframe.ModelFile{Bytes: b, Extension: "json"}
	return cfg.ParseConfig(name)
}

// Generate converts the embedded URDF into SVA JSON with per-link bounding-box geometry. It is
// what cmd/genkinematics writes to stararm102.json; the test suite checks the two agree.
func Generate() ([]byte, error) {
	cfg, err := referenceframe.UnmarshalModelXML(URDF, ModelName, nil, nil)
	if err != nil {
		return nil, fmt.Errorf("convert URDF: %w", err)
	}
	for i := range cfg.Links {
		data, err := meshFS.ReadFile("meshes/" + cfg.Links[i].ID + ".stl")
		if err != nil {
			continue // frames without a mesh (fixed-joint frames) get no geometry
		}
		lo, hi, err := stlBounds(data)
		if err != nil {
			return nil, fmt.Errorf("mesh %s: %w", cfg.Links[i].ID, err)
		}
		// STL is authored in meters in the link's own frame, which is the frame the SVA link's
		// geometry is expressed in (rdk's URDF conversion keeps a URDF link's collision on the
		// same-named SVA link). Convert to mm.
		size := hi.Sub(lo).Mul(1000)
		center := lo.Add(hi).Mul(500)
		cfg.Links[i].Geometry = &spatialmath.GeometryConfig{
			Type:              spatialmath.BoxType,
			X:                 round3(size.X),
			Y:                 round3(size.Y),
			Z:                 round3(size.Z),
			TranslationOffset: roundVec(center),
		}
		cfg.Links[i].Translation = roundVec(cfg.Links[i].Translation)
	}
	for i := range cfg.Joints {
		cfg.Joints[i].Min = round3(cfg.Joints[i].Min)
		cfg.Joints[i].Max = round3(cfg.Joints[i].Max)
	}
	// UnmarshalModelXML builds links from a map; sort for a stable file.
	sort.Slice(cfg.Links, func(a, b int) bool { return cfg.Links[a].ID < cfg.Links[b].ID })
	cfg.OriginalFile = nil
	var buf bytes.Buffer
	enc := json.NewEncoder(&buf)
	enc.SetIndent("", "  ")
	if err := enc.Encode(cfg); err != nil {
		return nil, err
	}
	return buf.Bytes(), nil
}

// stlBounds returns the axis-aligned bounding box of a binary STL file.
func stlBounds(data []byte) (lo, hi r3.Vector, err error) {
	const header, rec = 84, 50
	if len(data) < header {
		return lo, hi, fmt.Errorf("file too short (%d bytes)", len(data))
	}
	if bytes.HasPrefix(bytes.TrimSpace(data[:5]), []byte("solid")) && len(data) != header+rec*int(binary.LittleEndian.Uint32(data[80:84])) {
		return lo, hi, fmt.Errorf("ASCII STL is not supported")
	}
	n := int(binary.LittleEndian.Uint32(data[80:84]))
	if len(data) != header+rec*n {
		return lo, hi, fmt.Errorf("size mismatch: %d triangles need %d bytes, have %d", n, header+rec*n, len(data))
	}
	if n == 0 {
		return lo, hi, fmt.Errorf("mesh has no triangles")
	}
	lo = r3.Vector{X: math.Inf(1), Y: math.Inf(1), Z: math.Inf(1)}
	hi = r3.Vector{X: math.Inf(-1), Y: math.Inf(-1), Z: math.Inf(-1)}
	for t := 0; t < n; t++ {
		base := header + t*rec + 12 // skip the normal
		for v := 0; v < 3; v++ {
			off := base + v*12
			x := float64(math.Float32frombits(binary.LittleEndian.Uint32(data[off:])))
			y := float64(math.Float32frombits(binary.LittleEndian.Uint32(data[off+4:])))
			z := float64(math.Float32frombits(binary.LittleEndian.Uint32(data[off+8:])))
			lo.X, lo.Y, lo.Z = math.Min(lo.X, x), math.Min(lo.Y, y), math.Min(lo.Z, z)
			hi.X, hi.Y, hi.Z = math.Max(hi.X, x), math.Max(hi.Y, y), math.Max(hi.Z, z)
		}
	}
	return lo, hi, nil
}

func round3(v float64) float64 { return math.Round(v*1000) / 1000 }

func roundVec(v r3.Vector) r3.Vector {
	return r3.Vector{X: round3(v.X), Y: round3(v.Y), Z: round3(v.Z)}
}
