@echo off
cd /d "c:\Users\TEST03\Desktop\NewProject\MDK"
if exist .git\index.lock del .git\index.lock
"E:\Git\cmd\git.exe" config user.name "TEST03"
"E:\Git\cmd\git.exe" config user.email "test03@example.com"
"E:\Git\cmd\git.exe" add source\SD.c source\adc.c source\bsp_sd.c source\main.c source\sdio.c source\tim.c source\usart.c
echo === ADD COMPLETE ===
"E:\Git\cmd\git.exe" commit -m "Add source .c files"
echo === COMMIT COMPLETE ===
"E:\Git\cmd\git.exe" log --oneline -1
echo === DONE ===
