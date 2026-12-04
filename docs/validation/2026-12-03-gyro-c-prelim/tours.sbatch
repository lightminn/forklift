#!/bin/bash
#SBATCH --partition=compute
#SBATCH --cpus-per-task=1
#SBATCH --mem=4G
#SBATCH --time=00:30:00
#SBATCH --job-name=gv5c_tour
# Preliminary C survey tours (gyro plan v5 9.4 C-a, 4.3's rule with V-G2 3rd try's F2 margin and refine):
#   sbatch --array=20-29,98 --output=W/tours/tour_s%a.log tours.sbatch SNAP W
# SNAP: the snapshot root; W: the run folder holding restore/ (the old U16 and vg2b inputs) and tours/.
SNAP=${1:?snapshot}; W=${2:?work folder}
S=$SLURM_ARRAY_TASK_ID
T=$W/tours
U16=$W/restore/test_runs/live/pc_uc_u16_pc11_14a7db6/run
BASE=$W/restore/test_runs/live/vg2b/steer_s0/epoch_1/run/result.json
cd "$SNAP" || exit 2
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
PYTHONPATH=src:tools /home/projects/forklift/.venv/bin/python docs/validation/2026-12-03-gyro-c-prelim/scenes.py "$BASE" "$T" "$S" || exit 3
PYTHONPATH=src /home/projects/forklift/.venv/bin/python tools/survey_tour.py plan --result "$T/scene_s$S.json" \
  --tour config/slam_survey_tour.yaml --reference-run "$U16" --margin-m 0.3 --refine 6 --out "$T/tour_s$S.npz" > "$T/tour_s$S.stdout"
echo "EXIT $?"
sha256sum "$T/tour_s$S.npz" "$T/scene_s$S.json"
