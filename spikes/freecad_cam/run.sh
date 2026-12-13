#!/bin/sh
# run.sh <part file in /parts> <out name>
/opt/conda/bin/freecadcmd -c "import sys; sys.argv=['x','--','/parts/$1','/work/out/$2']; exec(open('/work/cam_job.py').read())" 2>&1 | grep -v '%)' 
