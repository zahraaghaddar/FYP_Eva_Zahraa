#!/usr/bin/env bash
set -euo pipefail

trace=${1:-ladder_pairs_trace.log}
config=${2:-config.xml}
reverse_mode=${3:-}

test -s "$trace"
test -s "$config"
test "$(grep -o '<block position=' "$config" | wc -l)" -eq 36
grep -q 'gridSize="64,36,20"' "$config"
grep -q '^INITIAL_VALIDATION groundedStraightLine=1 destinationEmpty=1 unique=1 permanentPairsAdjacent=1 globalComponents=1 remoteStaging=0 pathMarkers=0$' "$trace"
test "$(grep -c '^PAIR id=P' "$trace")" -eq 18
test "$(grep -c '^WAVE_COMPLETE wave=' "$trace")" -eq 5
test "$(grep -c '^ATTACH_GATE_PASS wave=.*acknowledgements=2 rungMotionAuthorized=1' "$trace")" -eq 4

summary=$(grep '^SUMMARY ' "$trace" | tail -1)
for token in \
  'totalCatoms=36' 'totalPairs=18' 'grid=64,36,20' \
  'initialLineX=24..59' 'initialLineY=5' 'constructionX=40..49' \
  'railPairsCompleted=14' 'rungPairsCompleted=4' 'rungsCompleted=4' \
  'nativePivotsOnly=PASS' 'directRelocationsAfterStartup=0' \
  'teleportations=0' 'unauthorizedMovements=0' \
  'permanentPairsIntact=18' 'groundedSupportPaths=PASS' \
  'finalComponents=1' 'finalTargetMatched=1' 'ladderConnected=1' \
  'leftRailCatoms=14' 'rightRailCatoms=14' 'yellowRungCatoms=8' \
  'rungs=4' 'catomsPerRung=2' 'visibleGaps=3' \
  'groundContacts=2' 'roofContacts=2' 'bothBasesAnchored=1' \
  'physicalBalance=NOT_MODELED' 'camera=PASS' 'buildingCollisionMask=PASS' \
  'obstacleCollisionMask=PASS' 'visibleObstacleCount=4' \
  'routeReplanning=PASS' 'attachmentProtocol=PASS'; do
  [[ "$summary" == *"$token"* ]] || { echo "FAIL: missing summary token $token" >&2; exit 1; }
done

! grep -q '^ABORT ' "$trace"
! grep -q 'allPairsAdjacent=0\|allPairsGroundedPath=0\|occupiedUnique=0' "$trace"

pivot_starts=$(grep -c '^PIVOT_START .*nativeEvent=Catoms3DRotationStartEvent' "$trace")
pivot_completes=$(grep -c '^PIVOT_COMPLETE ' "$trace")
partner_approvals=$(grep -c '^PARTNER_APPROVAL_RX ' "$trace")
support_approvals=$(grep -c '^SUPPORT_APPROVAL_RX ' "$trace")
forward_pivots=$(sed -n 's/.* nativePivots=\([0-9][0-9]*\).*/\1/p' <<<"$summary")
destination_rejections=$(sed -n 's/.* environmentDestinationRejections=\([0-9][0-9]*\).*/\1/p' <<<"$summary")
sweep_rejections=$(sed -n 's/.* environmentSweepRejections=\([0-9][0-9]*\).*/\1/p' <<<"$summary")
test "$forward_pivots" -gt 0
test $((destination_rejections + sweep_rejections)) -gt 0
test "$pivot_starts" -eq "$pivot_completes"
test "$pivot_starts" -eq "$partner_approvals"
test "$pivot_starts" -eq "$support_approvals"

if test "$reverse_mode" = "--require-reverse"; then
  test "$pivot_starts" -eq $((2 * forward_pivots))
  test "$(grep -c '^REVERSE_PIVOT_PLAN .*exactTraceInverse=1 freshAuthorizationRequired=1' "$trace")" -eq "$forward_pivots"
  test "$(grep -c '^DETACH_GATE_PASS wave=.*acknowledgements=2 rungReverseAuthorized=1' "$trace")" -eq 4
  expected=4
  while IFS= read -r wave; do
    test "$wave" -eq "$expected"
    expected=$((expected - 1))
  done < <(sed -n 's/^PROTOCOL_BEGIN mode=DETACH wave=\([0-9]*\).*/\1/p' "$trace")
  test "$expected" -eq 0
  grep -q '^REVERSE_COMPLETE exactInverse=1 initialRestored=1 localSupplyRestored=1 all18PairsReturned=1 all36ExactInitialCells=1 permanentPairsIntact=18 duplicateOccupancy=0 collision=0 missingCatoms=0 reverseHistoryEmpty=1 allGrounded=1 components=1 result=PASS$' "$trace"
else
  test "$pivot_starts" -eq "$forward_pivots"
fi

if [[ "$reverse_mode" == "--require-reverse" ]]; then
  echo "PASS: forward ladder and exact reverse restoration trace checks."
else
  echo "PASS: forward ladder trace checks; reverse restoration was not tested."
fi
