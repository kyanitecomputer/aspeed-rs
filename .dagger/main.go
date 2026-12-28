// Dagger CI module for aspeed-rs.
//
// Usage (from the aspeed-rs repo root):
//
//	dagger call check    # compile all chip targets
//	dagger call test     # host-side unit tests
//	dagger call ci       # full pipeline
//
// aspeed-data comes from GitHub at a pinned commit. For local changes to it, pass
// --aspeed-data ../aspeed-data.
package main

import (
	"context"
	"fmt"
	"strings"

	"dagger/aspeed-rs/internal/dagger"
)

const (
	rustChannel = "nightly-2026-04-01"

	// aspeedDataCommit is the aspeed-data that the crates are built against
	// unless --aspeed-data names another one.
	aspeedDataCommit = "a9a5b8d13406546c21c6f0a548be6f3e2c742487" // main
)

// chipTargets lists every (feature, triple) that embassy-aspeed must compile for.
var chipTargets = []struct{ feature, triple string }{
	{"ast2600-ssp", "thumbv7m-none-eabi"},
	{"ast1060", "thumbv7em-none-eabihf"},
	{"ast2700-bootmcu", "riscv32imc-unknown-none-elf"},
}

type AspeedRs struct{}

// sibling returns dir, or if it is not given the repository of that name at the
// pinned commit.
func sibling(dir *dagger.Directory, repo, commit string) *dagger.Directory {
	if dir != nil {
		return dir
	}
	return dag.Git("https://github.com/kyanitecomputer/" + repo).Commit(commit).Tree()
}

// rustContainer returns a Rust nightly container with all three embedded targets
// and the aspeed-data sibling mounted at the path the Cargo.toml expects.
//
// No cache volume holds the cargo registry: cargo unpacks crates without a lock
// that works across containers, so that parallel builds break each other. The
// crates are downloaded once for all targets that are built from the container.
func (m *AspeedRs) rustContainer(src *dagger.Directory, aspeedData *dagger.Directory) *dagger.Container {
	return dag.Container().
		From("rust:1-slim").
		WithExec([]string{
			"rustup", "toolchain", "install", rustChannel,
			"--profile", "minimal",
			"--target", "thumbv7m-none-eabi",
			"--target", "thumbv7em-none-eabihf",
			"--target", "riscv32imc-unknown-none-elf",
			"--component", "rustfmt,clippy",
			"--no-self-update",
		}).
		WithExec([]string{"rustup", "default", rustChannel}).
		// aspeed-pac is referenced via path = "../../aspeed-data/aspeed-pac"
		WithDirectory("/build/aspeed-data", sibling(aspeedData, "aspeed-data", aspeedDataCommit)).
		WithDirectory("/build/aspeed-rs", src).
		WithWorkdir("/build/aspeed-rs").
		WithExec([]string{"cargo", "fetch"})
}

// hostContainer returns a Rust nightly container for host-target tests (x86_64).
// aspeed-pac is a path dep so aspeed-data must still be mounted.
func (m *AspeedRs) hostContainer(src *dagger.Directory, aspeedData *dagger.Directory) *dagger.Container {
	return dag.Container().
		From("rust:1-slim").
		WithExec([]string{
			"rustup", "toolchain", "install", rustChannel,
			"--profile", "minimal",
			"--component", "rustfmt,clippy",
			"--no-self-update",
		}).
		WithExec([]string{"rustup", "default", rustChannel}).
		WithDirectory("/build/aspeed-data", sibling(aspeedData, "aspeed-data", aspeedDataCommit)).
		WithDirectory("/build/aspeed-rs", src).
		WithWorkdir("/build/aspeed-rs").
		WithExec([]string{"cargo", "fetch"})
}

// Check compiles embassy-aspeed for all three chip targets.
func (m *AspeedRs) Check(
	ctx context.Context,
	// +defaultPath="."
	src *dagger.Directory,
	// +optional
	aspeedData *dagger.Directory,
) error {
	ctr := m.rustContainer(src, aspeedData)
	for _, t := range chipTargets {
		_, err := ctr.
			WithExec([]string{
				"cargo", "check", "-p", "embassy-aspeed",
				"--features", t.feature,
				"--target", t.triple,
			}).
			Sync(ctx)
		if err != nil {
			return fmt.Errorf("check feature=%s target=%s: %w", t.feature, t.triple, err)
		}
	}
	return nil
}

// Clippy runs Clippy on the ast2600-ssp target.
func (m *AspeedRs) Clippy(
	ctx context.Context,
	// +defaultPath="."
	src *dagger.Directory,
	// +optional
	aspeedData *dagger.Directory,
) error {
	_, err := m.rustContainer(src, aspeedData).
		WithExec([]string{
			"cargo", "clippy", "-p", "embassy-aspeed",
			"--features", "ast2600-ssp",
			"--target", "thumbv7m-none-eabi",
			"--", "-D", "warnings",
		}).
		Sync(ctx)
	return err
}

// Test runs host-side unit tests for x86_64: embassy-aspeed without a chip
// feature, aspeed-hal once for each chip.
func (m *AspeedRs) Test(
	ctx context.Context,
	// +defaultPath="."
	src *dagger.Directory,
	// +optional
	aspeedData *dagger.Directory,
) error {
	ctr := m.hostContainer(src, aspeedData).
		WithExec([]string{
			"cargo", "test", "-p", "embassy-aspeed",
			"--lib",
			"--target", "x86_64-unknown-linux-gnu",
		})
	for _, chip := range []string{"ast2400", "ast2500", "ast2600"} {
		ctr = ctr.WithExec([]string{
			"cargo", "test", "-p", "aspeed-hal",
			"--features", chip,
			"--target", "x86_64-unknown-linux-gnu",
		})
	}
	_, err := ctr.Sync(ctx)
	return err
}

// FmtCheck verifies the formatting of the crates of this workspace. Not with
// --all, which takes the generated crate in aspeed-data in.
func (m *AspeedRs) FmtCheck(
	ctx context.Context,
	// +defaultPath="."
	src *dagger.Directory,
	// +optional
	aspeedData *dagger.Directory,
) error {
	_, err := m.hostContainer(src, aspeedData).
		WithExec([]string{"cargo", "fmt", "--", "--check"}).
		Sync(ctx)
	return err
}

// Ci runs the full pipeline: Check + Test + FmtCheck.
func (m *AspeedRs) Ci(
	ctx context.Context,
	// +defaultPath="."
	src *dagger.Directory,
	// +optional
	aspeedData *dagger.Directory,
) (string, error) {
	steps := []string{}

	if err := m.Check(ctx, src, aspeedData); err != nil {
		return "", fmt.Errorf("check: %w", err)
	}
	steps = append(steps, "check: ok")

	if err := m.Test(ctx, src, aspeedData); err != nil {
		return "", fmt.Errorf("test: %w", err)
	}
	steps = append(steps, "test: ok")

	if err := m.FmtCheck(ctx, src, aspeedData); err != nil {
		return "", fmt.Errorf("fmt-check: %w", err)
	}
	steps = append(steps, "fmt-check: ok")

	return strings.Join(steps, "\n"), nil
}
