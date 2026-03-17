#!/bin/bash
if [ ! "$BASH_VERSION" ] ; then
    exec /bin/bash "$0" "$@"
fi

# launch simulation first
./bin/simviz &
SIMVIZ_PID=$!

# trap ctrl-c and call ctrl_c()
trap ctrl_c INT

function ctrl_c() {
    kill -2 $SIMVIZ_PID  
}

sleep 0.1 

# launch controller
# ./hw2_controller&
# CONTROLLER_PID=$!

sleep 0.1

# launch interfaces server
python ../../core/sai-interfaces/ui/server.py resources/config_files/webui_generated_file/webui.html
# SERVER_PID=$!

# wait for simviz to quit
wait $SIMVIZ_PID

# onnce simviz dies, kill controller & interfaces server
# kill $CONTROLLER_PID
# for pid in $(ps -ef | grep interface/server.py | awk '{print $2}'); do kill -9 $pid; done