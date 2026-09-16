package fashionstar

import (
	"context"
	"fmt"

	commonpb "go.viam.com/api/common/v1"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/services/motion"
	"go.viam.com/rdk/spatialmath"
)

// Kinematics returns the 6-DoF model derived from Fashion Star's URDF.
func (s *stararm102) Kinematics(ctx context.Context) (referenceframe.Model, error) {
	return s.model, nil
}

// EndPosition runs forward kinematics on the live joint angles. Angles slightly past a limit
// are clamped so the full chain is still composed.
func (s *stararm102) EndPosition(ctx context.Context, extra map[string]interface{}) (spatialmath.Pose, error) {
	inputs, err := s.JointPositions(ctx, nil)
	if err != nil {
		return nil, err
	}
	safe, err := s.clampToLimits(inputs, true)
	if err != nil {
		return nil, err
	}
	pose, err := s.model.Transform(safe)
	if err != nil {
		return nil, fmt.Errorf("forward kinematics: %w", err)
	}
	return pose, nil
}

// MoveToPosition asks the motion service to plan and execute a move of this arm to `pose`,
// expressed in the arm's base frame.
func (s *stararm102) MoveToPosition(ctx context.Context, pose spatialmath.Pose, extra map[string]interface{}) error {
	if s.cfg.readOnly {
		return errReadOnly
	}
	s.exitManual()
	dest := referenceframe.NewPoseInFrame(s.name.Name+"_origin", pose)
	_, err := s.motion.Move(ctx, motion.MoveReq{
		ComponentName: s.name.Name,
		Destination:   dest,
		Extra:         extra,
	})
	if err != nil {
		return fmt.Errorf("motion service move: %w", err)
	}
	return nil
}

// Geometries returns the link collision boxes at the current joint angles.
func (s *stararm102) Geometries(ctx context.Context, extra map[string]interface{}) ([]spatialmath.Geometry, error) {
	inputs, err := s.JointPositions(ctx, nil)
	if err != nil {
		return nil, err
	}
	safe, err := s.clampToLimits(inputs, true)
	if err != nil {
		return nil, err
	}
	gif, err := s.model.Geometries(safe)
	if err != nil {
		return nil, err
	}
	return gif.Geometries(), nil
}

// Get3DModels has no visual meshes yet; the 3D viewer falls back to the collision boxes.
func (s *stararm102) Get3DModels(ctx context.Context, extra map[string]interface{}) (map[string]*commonpb.Mesh, error) {
	return map[string]*commonpb.Mesh{}, nil
}

// Properties: Cartesian moves go through the motion service; manual mode releases the servos.
func (s *stararm102) Properties(ctx context.Context, extra map[string]interface{}) (arm.Properties, error) {
	return arm.Properties{SupportManualMode: !s.cfg.readOnly, SupportCartesianCommands: !s.cfg.readOnly}, nil
}
