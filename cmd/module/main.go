package main

import (
	"fashionstar"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/module"
	"go.viam.com/rdk/resource"
)

func main() {
	module.ModularMain(
		resource.APIModel{API: arm.API, Model: fashionstar.Stararm102},
		resource.APIModel{API: gripper.API, Model: fashionstar.Stararm102Gripper},
	)
}
