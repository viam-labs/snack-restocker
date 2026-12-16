package snackrestocker

import "github.com/golang/geo/r3"

// The xArm station's values, which the tests pick with. On the machine they
// are the picker's attributes.
const (
	gripperName    = "gripper"
	sam3VisionName = "sam3-vision"    // vision service that segments the bin
	motionName     = "builtin"        // motion service that moves the TCP
	tcpFrame       = "gripper-tcp"    // frame the motion planner moves onto the bag
	pickViewSwitch = "restock-1-find" // pose the camera looks at the bin from
	// Top of the "bin" obstacle walls: its center z (170) plus half its height (380).
	binRimZ = 360.0

	// Gripper scale: 0 = fully closed, 850 = fully open.
	gripperOpen  = 850
	gripperClose = 30
)

// The "bin" obstacle's footprint (centered at (250, -439), 555 x 355 mm),
// from the table to the top of the bin.
var xArmBin = binBounds{
	min: r3.Vector{X: 250 - 555.0/2, Y: -439 - 355.0/2, Z: -50},
	max: r3.Vector{X: 250 + 555.0/2, Y: -439 + 355.0/2, Z: 450},
}

var (
	gripperRotations     = defaultGripperRotations
	hoverFallbackTiltDeg = defaultHoverFallbackTiltDeg
)

// xArmPickSettings is the xArm station's picker, with no step delay.
func xArmPickSettings() pickSettings {
	rim := binRimZ
	return pickSettings{
		gripperName:     gripperName,
		visionName:      sam3VisionName,
		motionName:      motionName,
		tcpFrame:        tcpFrame,
		viewPoseName:    pickViewSwitch,
		rimZ:            &rim,
		bin:             &xArmBin,
		hoverAboveRimMm: defaultHoverAboveRimMm,
		approachMm:      defaultApproachMm,
		graspDepthMm:    defaultGraspDepthMm,
		maxBags:         defaultMaxBags,
		rotations:       gripperRotations,
		fallbackTiltDeg: hoverFallbackTiltDeg,
		openCmd:         map[string]interface{}{"set": gripperOpen},
		closeCmd:        map[string]interface{}{"set": gripperClose},
	}
}
