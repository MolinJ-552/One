@echo off
cd /d "c:\Users\TEST03\Desktop\NewProject\MDK"
if exist .git\index.lock del .git\index.lock
"E:\Git\cmd\git.exe" show --stat HEAD
echo ===STATUS===
"E:\Git\cmd\git.exe" status --short
echo ===DONE===
