# CAM service (vendor CAM): FreeCAD 1.0 headless + a small job server on its own Python.
# Separate from the converter image: FreeCAD brings its own OpenCascade, which clashes with CadQuery's.
FROM mambaorg/micromamba:1.5-jammy
ENV QT_QPA_PLATFORM=offscreen PYTHONUNBUFFERED=1 PORT=8090
RUN micromamba install -y -n base -c conda-forge "freecad=1.0.*" && micromamba clean -a -y
WORKDIR /app
COPY --chown=$MAMBA_USER:$MAMBA_USER cam_job.py server.py ./
EXPOSE 8090
CMD ["/opt/conda/bin/python", "/app/server.py"]
