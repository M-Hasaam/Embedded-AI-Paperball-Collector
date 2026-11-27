@echo off
rem Opens the 3x3 graph window. Needs Python 3.12 (the py launcher).
cd /d "%~dp0"
py -3.12 grid_graph.py
if errorlevel 1 pause
