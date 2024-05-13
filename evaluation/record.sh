# Script to record an experiment
# Creates (overwrites) a folder for the new experiment,
# dumps the used parameters and records the
# /analytics/planning_step and /odom topics in a ros bag file.

if [ $# != '1' ]
then
  echo "Dumps used parameters and records /analytics/planning_step in a ROS bag file."
  echo "The experiment name defines the used directory and file names created in ./experiments"
  echo "Usage: ./record.sh <EXPERIMENT NAME>"
  exit 1
fi

# Create experiment directory
experiment_name=$1
experiment_dir="`dirname $0`/experiments/${experiment_name}"
mkdir -p "$experiment_dir"

# Dump used parameters
rosparam dump "${experiment_dir}/params-${experiment_name}.yaml"

# Create a file for additional experiment notes, containing current commit hash.
experiment_notes="${experiment_dir}/README.md"
echo -e "# ${experiment_name}\n\n" > "$experiment_notes"
commit_hash=$(git rev-parse HEAD)
echo -e "*Commit hash: ${commit_hash}*\n\n" >> "$experiment_notes"

# Record bag file
echo "Recording bag..."
echo "Interrupt (Ctrl^C) when experiment is finished."
rosbag record -O "${experiment_dir}/${experiment_name}.bag" /analytics/planning_step /odom
echo -e "\nDone."
