#!/usr/bin/env bash
set -euo pipefail
# All PX4 parameters/logs are local to this integration, never the PX4 checkout.
cd "${FUEL_SIM_RUNTIME:?Launch with fuel_xtdrone.sh}"
export PX4_SIM_MODEL=iris
export PX4_ESTIMATOR=ekf2
exec "${PX4_BUILD_DIR:?}/bin/px4" "$PX4_BUILD_DIR/etc" \
  -s etc/init.d-posix/rcS -i 0 -w "$FUEL_SIM_RUNTIME/px4" -d
