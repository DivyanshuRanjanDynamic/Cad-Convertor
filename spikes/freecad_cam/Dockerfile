# FreeCAD CAM spike (vendor CAM): headless FreeCAD 1.0 with its CAM workbench, from conda-forge.
# Test image only; not the converter image.
FROM mambaorg/micromamba:1.5-jammy
ENV QT_QPA_PLATFORM=offscreen
RUN micromamba install -y -n base -c conda-forge "freecad=1.0.*" && micromamba clean -a -y
WORKDIR /work
