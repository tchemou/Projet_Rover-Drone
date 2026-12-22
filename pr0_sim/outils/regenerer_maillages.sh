#!/bin/bash
# Régénère les maillages colorés du PR0 (crans T3 et T1) depuis les exports STEP SolidWorks.
# Prérequis (une fois) : python3 -m venv ~/.pr0_outils/venv && ~/.pr0_outils/venv/bin/pip install cadquery-ocp
# Usage : regenerer_maillages.sh [dossier_STEP]
set -e
ICI="$(cd "$(dirname "$0")" && pwd)"
PKG="$(dirname "$ICI")"
STEP_DIR="${1:-/mnt/c/Users/GLC/Documents/S1-MR/Projet-fin étude H4/PR0/PR0/STEP}"
PY=~/.pr0_outils/venv/bin/python
TMP=~/.pr0_outils/travail
mkdir -p "$TMP"
cp "$STEP_DIR/PR0_T3_230.STEP" "$TMP/T3.step"
cp "$STEP_DIR/PR0_T1_170.STEP" "$TMP/T1.step"
for CRAN in T3 T1; do
  OPT=""; [ "$CRAN" = T1 ] && OPT="--T1"
  rm -rf "$TMP/mesh_$CRAN"
  "$PY" "$ICI/step_vers_maillages.py" "$TMP/$CRAN.step" "$TMP/mesh_$CRAN" $OPT
done
echo "Maillages prêts dans $TMP/mesh_T3 et $TMP/mesh_T1"
