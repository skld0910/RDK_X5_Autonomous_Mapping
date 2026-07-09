#!/usr/bin/env bash
# Phase-0: RViz Fixed Frame checklist (VM manual + pointers to automated tests).
set -eo pipefail

cat <<'EOF'
=== RViz Fixed Frame checklist (VM) ===

Prerequisites: T1(--no-tf) T1b T2 T3 running, ROS_DOMAIN_ID=0 on RDK and VM.

Step 1 — Fixed Frame = odom_combined
  - Slow 360° arc turn (u/o, not long-press j/l)
  - Expect: robot model spins smoothly; scan may rotate with robot (normal in odom_combined frame)

Step 2 — Fixed Frame = map
  - Same turn
  - Expect: existing walls stay fixed; only robot icon rotates
  - FAIL if old walls smear in a pinwheel / fan pattern

Step 3 — Fixed Frame = map, robot stationary 30s
  - Expect: no new map rays / expansion
  - RDK automated check:
      verify_stationary_yaw_drift.sh 30 0.5

Automated stack checks (RDK):
  verify_official_alignment.sh
  verify_odom_map_frame_diag.sh
  verify_tf_laser.sh
  verify_pre_remap.sh

EOF
