#!/bin/bash
# Run one controller on modified mazes.
# usage: grader/run_seeds.sh <controller.py> <first_seed> <last_seed> [parallel_jobs]
CTRL=$1; FROM=$2; TO=$3; PAR=${4:-1}
mkdir -p work/runs
seq "$FROM" "$TO" | xargs -P "$PAR" -I{} sh -c \
  "python grader/run_one.py --project work/lab7_maze/webots-maze --controller $CTRL \
   --out work/runs/seed_{} --sim-time 900 --wall-timeout 600 --seed {} > work/runs/seed_{}.txt 2>&1"
echo "=== results for $CTRL ==="
for s in $(seq "$FROM" "$TO"); do
  echo "seed $s: $(grep -h '^RESULT' work/runs/seed_$s.txt || echo 'no RESULT line (see work/runs/seed_'$s'.txt)')"
  echo "         changes: $(tr '\n' ';' < work/runs/seed_$s/maze_mutations.txt 2>/dev/null)"
done
