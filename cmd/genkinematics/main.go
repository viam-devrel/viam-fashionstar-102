// Command genkinematics regenerates internal/kinematics/stararm102.json from the embedded URDF
// and STL meshes. Run it (go run ./cmd/genkinematics) after editing stararm102.urdf.
package main

import (
	"fmt"
	"os"

	"fashionstar/internal/kinematics"
)

func main() {
	out := "internal/kinematics/stararm102.json"
	if len(os.Args) > 1 {
		out = os.Args[1]
	}
	b, err := kinematics.Generate()
	if err != nil {
		fmt.Fprintln(os.Stderr, "generate:", err)
		os.Exit(1)
	}
	if err := os.WriteFile(out, b, 0o644); err != nil {
		fmt.Fprintln(os.Stderr, "write:", err)
		os.Exit(1)
	}
	fmt.Printf("wrote %s (%d bytes)\n", out, len(b))
}
