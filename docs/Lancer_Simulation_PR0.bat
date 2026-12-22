@echo off
rem Simulation du rover PR0 (Prototype 0, Rev. C) seul, sans drone : Gazebo + centre de commande dans WSL.
rem Cran haut T3 (plantes 230 mm) par defaut. Pour le cran bas : Lancer_Simulation_PR0.bat T1
rem Le rover attend a la station : la mission part quand l'operateur clique Lancer dans le centre de commande.
rem Pour un depart automatique sans operateur : Lancer_Simulation_PR0.bat T3 mission:=true
title PR0 - simulation rover
set CRAN=%1
if "%CRAN%"=="" set CRAN=T3
echo.
echo  PR0 : demarrage de la simulation (cran %CRAN%)...
echo  Le rover attend a la station : cliquer Lancer dans le centre de commande. Bilan en fin de mission dans \\wsl.localhost\Ubuntu\home\pagnol\pr0_rapports
echo  Centre de commande PR0 : http://127.0.0.1:8765 (ouvert automatiquement ; 1er lancement = creation du compte administrateur)
echo  Pour arreter : fermer cette fenetre.
echo.
start "" /b powershell -NoProfile -WindowStyle Hidden -Command "Start-Sleep 25; Start-Process 'http://127.0.0.1:8765'"
wsl -d Ubuntu --cd "~" -- bash turtlebot3_ws/src/pr0_sim/outils/lancer_pr0.sh %CRAN% %2 %3
echo.
echo  La simulation s'est arretee.
pause
