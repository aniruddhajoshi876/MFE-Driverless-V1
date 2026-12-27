#!/bin/bash
# =============================================================================
# Build the MFE Driverless simulation Docker image.
# Usage: bash scripts/docker_build.sh
# =============================================================================

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"

ENABLE_CUDA=false
if nvidia-smi &>/dev/null; then
    ENABLE_CUDA=true
fi

echo "==> Building mfe-driverless-sim image..."
docker build \
    -t mfe-driverless-sim \
    --build-arg ENABLE_CUDA=$ENABLE_CUDA \
    "$REPO_ROOT/Docker/fs-driverless-sim"

echo ""
echo "Build complete. Run the sim with:"
echo "  bash scripts/docker_run.sh accel"
