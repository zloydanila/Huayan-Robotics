#!/bin/bash
# Read macOS IORegistry only. No driver, sudo or connection to the arm.
set -eu
echo "Проверка соединения Ferret в течение 12 секунд. Съёмка не запускается."
prev=; changes=0; missing=0; speed=
for ((i=0;i<48;i++)); do
    sample=$(/usr/sbin/ioreg -r -p IOUSB -n 'CR-Scan Ferret' -l -w0 |
        /usr/bin/awk '/"UsbLinkSpeed" =/{speed=$3} /"sessionID" =/{sid=$3}
            END{if(speed && sid)print sid, speed}')
    if [[ -z "$sample" ]]; then
        missing=$((missing+1))
    else
        if [[ -n "$prev" && "$sample" != "$prev" ]]; then changes=$((changes+1)); fi
        prev=$sample
        speed=${sample##* }
    fi
    sleep .25
done
if [[ -z "$prev" ]]; then echo "Ferret не обнаружена в USB."; exit 1; fi
echo "Скорость USB $speed бит/с. Пропущено опросов $missing из 48. Смен подключения $changes."
if ((missing || changes)); then echo "Нестабильное подключение. Не запускайте съёмку."; exit 1; fi
echo "За время проверки разрывов не обнаружено. Работа под нагрузкой пока не проверена."
