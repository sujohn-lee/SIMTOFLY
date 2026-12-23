#!/usr/bin/env bash
set -eo pipefail
VERSION="6.0.0"
WORKSPACE="${HOME}/ros2-ardupilot-sitl-hardware"
PACKAGE="${WORKSPACE}/src/simtofly_control_gui"
PY_PACKAGE="${PACKAGE}/simtofly_control_gui"
STAMP="$(date +%Y%m%d_%H%M%S)"
BACKUP_ROOT="${HOME}/.ros/simtofly_control_gui/backups/V6_${STAMP}"
fail() { echo "ERROR: $*" >&2; exit 1; }
[[ -d "${WORKSPACE}/src" ]] || fail "ROS 2 workspace not found: ${WORKSPACE}"
[[ -d "${PACKAGE}" ]] || fail "Existing simtofly_control_gui package not found: ${PACKAGE}"
[[ -f "${PACKAGE}/setup.py" ]] || fail "Existing setup.py not found. No files changed."
[[ -f /opt/ros/humble/setup.bash ]] || fail "ROS 2 Humble setup not found at /opt/ros/humble/setup.bash"
command -v colcon >/dev/null 2>&1 || fail "colcon is not available. Source/install ROS 2 build tools first."
LAUNCH_FILE="${WORKSPACE}/src/simtofly_mavros_sitl/launch/sitl_mission.launch.py"
if [[ ! -f "${LAUNCH_FILE}" ]]; then
  mapfile -t CANDIDATES < <(grep -rl --include='*.py' --include='*.launch.py' --exclude-dir=build --exclude-dir=install --exclude-dir=log 'sim_vehicle.py' "${WORKSPACE}/src" 2>/dev/null || true)
  [[ ${#CANDIDATES[@]} -eq 1 ]] || fail "Could not uniquely locate SITL launch file containing sim_vehicle.py (found ${#CANDIDATES[@]})."
  LAUNCH_FILE="${CANDIDATES[0]}"
fi
grep -q 'sim_vehicle.py' "${LAUNCH_FILE}" || fail "SITL launch file does not contain sim_vehicle.py."
mkdir -p "${BACKUP_ROOT}"
cp -a "${PACKAGE}" "${BACKUP_ROOT}/simtofly_control_gui_package"
cp -a "${LAUNCH_FILE}" "${BACKUP_ROOT}/$(basename "${LAUNCH_FILE}")"
echo "Backup created: ${BACKUP_ROOT}"
python3 - "${LAUNCH_FILE}" <<'PATCH_LAUNCH'
from pathlib import Path
import re, sys
p=Path(sys.argv[1]); source=p.read_text(encoding='utf-8'); marker='${SIMTOFLY_PC2_OUT}'
if marker not in source:
    shell_based=bool(re.search(r"bash.{0,100}-c|['\"]-c['\"]|shell\s*=\s*True",source,re.S))
    if not shell_based:
        raise SystemExit('ERROR: Launch file does not clearly run a shell command; refusing to inject the UDP output.')
    updated,count=re.subn(r'sim_vehicle\.py','sim_vehicle.py ${SIMTOFLY_PC2_OUT}',source,count=1)
    if count != 1: raise SystemExit('ERROR: Could not safely add the SIMTOFLY_PC2_OUT hook.')
    p.write_text(updated,encoding='utf-8'); print(f'Added PC2/QGC UDP hook to {p}')
else: print(f'PC2/QGC UDP hook already exists in {p}')
PATCH_LAUNCH
mkdir -p "${PY_PACKAGE}"
base64 -d <<'SIMTOFLY_V6_PAYLOAD' | tar -xz -C "${PY_PACKAGE}"
H4sIAKi5H2sC/+097XLbOJLz20+B427VUDMU9WHLzsiru1VsxVGNPxRJSTaXc7FoEZJ4oUgOSfkj
jqvuIe5B7hnuUe5JrhsASfBDsrM78e5diCpbEj4bQKPR3egG9Ibe+PPIvH1NTYsGP3yT0ORh02ez
2d5Pv2N8q9lu7f5Abn94hrAOIzOA5n/4PkO7TVaRvaK91sEvB63d3c4vHb2580MVvpNgGLZrR4ah
+3ffrA1c1Pt7e1vXf6uz2zzYa7X3dndh/bcO2p0fSPM513/gedG2fI+l/5+d/2sahLbnGgbpEWVP
b+pNpVr/303Qq/2/2v+r/f+7DTPPjQLPMRZr+5uxAI/t/wedvdz+3+6029X+/xzBXvleEJHwLtSC
mePf7cwDb0VGd2+ijv4mem9bCxqFROR60/d9x56ZEfALPKM+8wKqB15ouJ5F43xHHKnOIUpkA+xa
mbZr3Niu5d3E+c4g6j2L2bHonGAO1QwWYe/cc2mtu0MgMKh0ZFJ5Ev6rHRJsrie1o0Kc6fs9GUQV
eqVD/mtI4w330hZVrCFJ0MMlRNVYi1Fw1w1otA5crFGnt3RmiKS57ZqOc8chi/OKGuaOvVhGUNE6
gp+umta9Ml1zQQM9jDzfgPKiMgz0dkb9iAzYB4Dc9c0wTFIRRN2iIXTyjg0wVsoHJG1mx54Tw3DN
FTWMXk8xDDbQhtLF3tNbGDc2rrXaTrX/V/t/tf9XIbv/B7Txjdvge3xn8/qH79n9v9nZ2/+BdKr9
v5L/Kvpf0f8qfFv6/42VwI/qfwv0v72/V+l/K/pf0f/npf9tWICtvYr+f2/0f+a5c3vx99L/Abcv
6P/B7l7nYB/p/x4kV/T/GQJTz/lmtHTsq1gtN4KfO/3RyHg3GE+GF+d4MLjPDwbfX4x/nYz6RwOI
w2z60ltRtUYaRAm8sF03A2vt244X1UM7cupL+H1jBlTZGV9MjMlg+nYkCqpKw/OjBhRqLNerK4c2
Qhqtff3KDJdKbefkXzO5pWYWn42bsGG7MG2OIxfaeZ+2kIIJJcrynl6cGMfDcbF61GU2QnsVeXPn
zpC04w3HW4TKzrvB6cXRcPrBmF6Mhkc4Mo2Vec0K0cj3bDcyrqnjzezorjFbWfjDWCMAK59ays5R
/2ww7kuFb7zAsRp2YIdGsHZvzLvGyrOow2Nu7GhpLOzVlemIaPHDsd1PDd+OZkuDfQ2pG3pBY2au
aGA27JW5oA3qmjCsRhgF1FzZ7kLZOR686r89nRqjo7YxxGFSWr+09db+C72lt1qdbIbRxXjKsux1
Oq3qRPj/a/iH4P92WwX+r3lQ8X/Pwv91cvxfZ19vvzh4US3474j/8wNvRsPQiA+qfmdGcDv/19rd
bbYS/m+/g+t/rw1sYMX/PUMQLJ8X7sQnwUuH3iY/7IVrOsmv9ZXAlDgGKUdyEIwyRMxCJgyYRhLO
TyMxV6eR90mc4MR2dv5AjikwocDARNS5I469siNqkcgj0ZICJKu1w051G1AhCWlwbQMkBM89LWK7
LNO7fRLQ39Y0jHSsziOuFxHTssiCujSwZyx3CP2YLYkZEsW/i5aeq2hEYVyhRryAKBENVnjMq5Al
Dai+czEeve6fG6PxxdFgMjFG/el0MEaeWOXn08CRInRfFp8RKBrAl5ljUzf6ArHA/y3tmUP/DdbU
F2SOZ8D1Qh7gGWEob+9YvCIq4ozkF+jZ5/aX4LcIc61MHz9gdEPPoV+QySaOuXZnwMTWdnZmjhmG
ZMRn5YwvX346rSjKNDBnn0Jy8nZY50VgpMQEkkXgrf2QmK5FADzTDcnaJ59c78Ylk+HZ9OLV6Qfi
0HnkoXmgDpWxSvGUPlYWqiF15hoBtriWnodjnA5RMDzwPxstmoYJ6JH7h2zaEgBx4pSkKeCIXeBc
RUuf6J3Ukg95s9XqCxqpmCnJI07xfWKHDBXQrIB12dd9D8/hMQEj0yaNcEkhhbc481ZAEi2NLDgX
TYPeK9MJqQQGsN8M7I9JDLMTUEJvHcwouWfLSf9t7UVUhUrUZDXUag+KlisUAeaSfyL1ebFcvHSg
GPnyhWyqXsr2NbW/nzyp9velsF8m3+x5OlLdTOt8mH7OjxOGH+ktIxknExA8xoNXw7/0mGiY1FRv
AUei//KjtrEorMnXPeWPaQ2NK9vt/hGjlS3FTo+N0+HLcX/8wSjWAKSocfti39jfqwPw69v6wl13
cxm6f7zP1dGtP5S2eP7OGJ2+PRmeQyPq3AYUlBtTSB0pE4zSFfTahdVu0ZkeeqTuByBRkvpvazsi
7X9uWPS64a4dBycpCta0VtoYTMNHqBGaSJpVyOUhkkiXyKPNkozJh8l0cMbAN1pGEyG07IABJNdQ
Uw7J3N4ynFjleHAynEzHH3qNaOXjFNYDurBhJu/ELOowM7k6LvPrVQFRmtTpIVHIzwRaVfR/B8Fa
FThEPopleVlLly1u4lFKJzYvXY1Q91q2LxJ4y0hJTG+ylEama+pc+XgPyQ+XxHSgXusuJlK6UsuU
EH1hjSYJYrPTV59ghFXfDGCbCHtTmEmA6xbGyfA+sZ9pXaibAfoSKywasJAZAAiNkuTi9BPyeT51
VSwDm5oJO9rVej6Hrc9d9Fq1jNVSBlhGTJPdXR+xWgoT/THeJpW6M4MPNiiCYBbHu3ZZRJXZjdVj
hCRmD2pQS2R566jHe8B+0iDoSdBMpscXb6fFyticGy69MYD4owl7PJAwwfc//eSFOnyzA8/VyE8/
qfAdt/f7h9pDtqotxliZfBxAfeZ4IVVzc23a0iRnd6WPMFmXMLx+6YYXp/KfO1vQjfUWNvDR8Lh3
D/uXbT1o8W5eZ7t5HH2IW2+X3CMWPCiF3RAHKbPFGp47o/kdDzk7nJZWR1oJogZpbqB4Fk+egCOA
GGWIkKkmoreRmM6Z6UOr1ABo/HUcGYMnPtPCEk0wGGOz9kvZhxzr4Hu+yugGowzFZSXP2abMQEV4
jize4GLbhjwFrCPMBlAibZ7/V3NAAJMfMzmPUjRkkWbrAIkSMOARco+AcFfwdWkzNrKcxm0mK3/Y
sEbJinGcyLLPlrYDTH5AgcVfAj0MeWMZNlXPVArr+pPtOP5CZeiuCSFFnwxPgDE/qxUGv0A4fP3G
tCM1xqHd0vmQkHzKMw5ufTugVrG+kqG0bIsNJ9pfEnMOLD8R8B1CdtcCgowRvw5PT1HCyXY3N8oJ
Em3pOVZULCW6IsSDU8/7tPYHQeAFAsdKW8mNTntjtZtHKFv7Ziiye1BJmWRRoLgGcY+icIYgsqVD
KO/wPRSXqSGuDEkKiMWDkhYSOpJZWdsBICkAPrXkGaXADzzeDcYZJJUBfGEEMw8RFLAnOiQCJDZo
5AaTQLqbfZJFNokSBnQOBZeMikgEZA77IaNj2A7K0A5wIGqOpIAQvgrVWo4fwtGDLI8O4Ib+4bIA
0qLes0o4GUGm96FWhvwls5ASeVwRhhf4QGGNlRnBMIT5fqIozIX6CEgP5sHllwwVAx14ltkSD0yA
/sDULZYJ/ctKzIkoLEYBy6Ittu0YNyDpL1XFR4iUTfyj8lH0AyYZM+LQrV3z2rQdbB2owycbUYbw
LtXj1kWpxygwdDPLyuEG/VHAhJsykiD2ZQ7/y1UbJXxbjkxs3ZwzSwwBkuaXDRcgmtrUSGsLi50b
I0E6RW9hcO5z9T50RRTnHuEjsH21Jq93pGd66FDqqy29k8azBrYOGdLWZxwybFcesl6PNB9Hpngz
QfKAO0pA0eof8TxB+BPzM73yGv3AWo/wiDajSMuSqHIwWo+D4XrFBUZSxQ+HCiYwsyU+nTwW8YJ1
OsWLHNSIFyyqiBcZ/op5ZeSohtS9yfRiRPqnpzDMSNCxczF1SJRlOTKhy50ShHYDiS1bB4zpy+w3
peCMueyZDnXpHOdpSAY2TlzLqGguT7yJPALSkdiZQlTEgmCBPjM28P9sE2RuPhlyGcsEfAyYKpmn
x5pklm1Hkj6y5apzqsr+rzr//Z3s/yr77+/z/Df23/z72H+3dtutvP13df/H857/rtDkj+2+3L1U
9uZN3XgX1FvRKLgzVuEi1OFfnGV6A2wNzwOcViH5leOZ0f5e6Ulx1qBOHGjKjr34T7AHheNHmV1b
+zRQa3qSrpRZ8eUZn9hWz/DXVz0WMwNJMKL420G2JVBZ37QsmFqrmauIG+ZhsbB3b3bLqxLjoM2V
2JAPTQTvzQcFK2RsosnEIwXABeFDYSZ+8Hln3ii1h2QMYqi5WnCuBdpakzWDqx4DGr2FVzoem5iB
ftubY+vqXI68E5GBHPlZRK5ZpOku1o4Ue1c7LA6dLvqormoJkLyHHETz1g41iy4CmmF3Vz0xIhxS
y4zMHmKiHpiWbbqhypuMC8YtS2P9EWu+lJuvSHrF/1X8X8X/VeFJYeVZa4eG39QF/Ov9v1vt/cr/
u6L/Ff2v6H8VnoX+f0sX8K/3/97d3a/k/4r+V/S/ov9VeBb6j+dpa1dcnPc7bwKP0P/d5m47R//3
Os3div4/RxBaWNs3LStAz56t9z/y39qbEzzkfund4jfbOjXv0Abzzal5RR34sF06sGyIOIMKzQWF
jEL1y6+LzCqAs17JWt4HOdEIS/h5xpBWFeDUEocXKNN4c3JE8MpEtPZBw7GQRvB9wV1drk3HtjiK
b3Zp4cZXeRvxgn6ZZ6sdkivvtpeMiIpAkAZBMM76706H57+Si7fT0dupAlkXPWnAVCiYapEXOswA
75DKR5JXNRwRMTVKTWtqzVgJavu9ZKTV7BhiQ1JtIjsUbm1v7u3xiOCUQEOttCGM2dAUzo+cTYfB
PjNv7dV6BVVHS7X1olkGDOaFJlq1vDkuvbbpTU/Ak9TMo7Hy915gvQ9MX2VWM2U187xaG3urtdPB
0tEC52hpugtqIQK6dCaKrH2Lael5yUx3nlom6QbMKg0yc8xOKQ55ggQsTL08mdn61FSJnkvgZx6F
YZkCnOpcmQynp4SbFXVJvY7Wm2vL797LQwAYLIxg0Br+xz9xjPnnHx9EtqTfhYww15BNSWHjLeXP
YZgNaUJO9OHoeq/Pv6vlcBTs79+ZzpoKM1WJhOg3ZpB6gylDly1mwteIoikDF02KTL7GCbYbLxwd
l56wHmHeXpv9IBDXbVdC043ASvZ/rT/1MOufevudzm6ny90BpG78bR1MVmXaxTiK28u00N6LNb2x
oyJurjyKFYAHWPNDdePD9xEq+a+S/2T5b/+guv/re5T/+O3lsamE87teAvGI/Ndp76XyX6fThvXf
qfR/zyv/pfY/seh3BJJaIvdFTxMLhQA4WofLl+so8lztzbG3vnLoxLddJi6+g/+xuPha+i6LkbEo
JSS/VwwzjxLE3CT8vfYcqx559ZV3TRMLGZIi9CGx0ZcvtsZBtw8CIp3tWfaMxJd3bbvqAG2ivlo4
ZFwWe6wA/4nflh2AKIHecFjPIbnuSQPDGeqkasEU9hIhLaTMcc70/cDzAxt9WhJzb4K3hBHV9YIV
vlOAPnvHg2NmWATCKNqC5wemppMpOtxxOkAsj3J/GDNYaSQyP1HizecoATggPzP+UgBUJo5JSZPo
DqZ9SUHWUa7M2Sc0i3et7h/m83lzNj9E+QBydl/4t4dY6bUkG4la0iHICdixKRaZDKbT4fnJpFyy
PiyVcaeB6YaOUA34lFpZqZpF9bJYq2YSsXNjFAlVvaXtFpImADmUjKgP6YVUxvmreqdYbD2f29A3
smqESplgy3IyEb68Xx/MG4I3p2Rl9zvzZlNnICntSkf7pZlLkDrSySXxXrQLJeI+WHSxoReQk8n9
2QnP6EFw+cqz/fri9Jj0ycu30+nFOZlekLOLdwPyP//xn2Q8OB30JwOMQ/cD1iCgQAYRsLasHwaK
O1qgzTR2a8xHVXl1MX7fHx8rTGOgthAbYABrmqqcDl5NFRxOTW2yDx49Hp68ZvFtjK+nCS/7R7/y
qtpYVV2u6+0IG9jFEqwuFnl88f4cM4voOou/FPK9ccVIqIp90lKoJZ1J5Pk9idiqSjwMmKLPHBs9
VLKKC0wR4yTPDcSWzEt28GDucgvxQ/89GV9M+9PhxTmTPD3AtpSqq7xEjCVxfyCXxory4UUKyP+x
MUAM31hCjHyhSJ2VkUEXTe/knGrMaB0mlHR4fMoRCTaChCyuuDjO0FcqhPjdh43IXQFZV99EOvtx
RFEgzzUtlYpTJhEI4LOlpNeJu8Y2FodvfNIcpzvLVWaGMQtqHJmiDbaa1Xo1sT9TtdVqa3sv4pRX
3mwdjjyY/zsE9dxjEXFqfx15Y+pTM1L5ZTYYj46loYQsjrm6skySblRWN+5XEKlJdI0VDqhDzXAD
qvHOyasd+1hD3Ykdsqs58fYBp8AH1JgrWEnxWtmlH1asFZMgLkwgU5MpQD9g02AT326S15+VWtHV
XpqAGzPsZWuWvV1LN3TZmw+Kd1MmIDGaFYjbLMXQFFZc0CPYwBHYBEUBSORYbAewTwJeMDZGBMs+
34n4gpNMH5i3bs6BVNgS53oMvexJ+9U1o/8yc5P2a/5TqAXwt4a/u58yxrzJXiHK16SBj18zkhWc
bDYqg95K/1Ppf6rz/yp8W/2P8KkI78KIrp73/H9vt5W3/9rbO6j0P88SvoXOZ+LYsJd8he4no+85
YZg4YYi4SdczdC3gYOGfGxHU7miEeUqxM37gMITvUazjeB6lTtxY7/5hu0YnsiOHJlLI9PV4MCD9
vwwn5GR49rJ/So4uzqfji1OUQFjWr5A9WP6svIsOUpt9ymJZE3Op18xPS74wDFrOSpjjwWQwRUf/
GNj+XwYTfuoIectlTpaUA7QsLh4R2TcOYSZfiBzFZzobx/qyRdpi3ZNlLdbR7gYNEybqa5/NfizW
SrPJZVoHgU1msak3//u/lDj6kRkL2froiXWC6a+9wP4M+GM6SXKqnKm3XjRBLIZ/mAirqUylA1+z
JTRuexEnHNOZvQJxT21JkYnGhsM+YwBmJ/xocD4djGW3SQ4d4+HzthFCanQ1s4dj2BWXv/FumhoT
F1nbX1Pax0dheVkOYAHLREF2AxK1xD2PciXQVY4CJipYkq4kK1ZWWmAzMdmQhHqAojxlFs8qoIkU
zfCgEMuHIo0WbcbVlorLqQYlzsadHnu8DY3XqTEIU4Eq7jF3v8yoFArFernaLxMcvAKp7tOE3TIW
xkpeNoGlCQnecgUh0/iq1k+tZk3COZ5m1crbiDUSxUaSFIYVscOnGSvE+N29HNNEn12pz1bPbbSa
hXG8/Ni+LO9LSb4s8I9V9CR4EbdLZqhQeeuJULYuNw7/Y1U+Bd44NgW5WG/zUrJIure6emv+wMlL
qi0QrsGZytmOUHZDGfOIzjRTsqgriaWS/yv5/2+V/6v3375b+T99X+H39wB7RP7fb3Zaufff9prV
+5/Pav/BX/34awX+xyT7J3oCyI+jCWXAJEHLTaoANHpu8GvviGPP6exuhteICw3AVYDZ+TMX7HE0
kryHtkUpIN7B0TJOMX+dlkBU1ROfCSMmVdzL/NquO+DcGUgPIKwrLZ0wk++fyUn/XwcvL+DL2XCC
L/aBeD+Z9sdTvJ7w7Sk/oNUUfJJP0dJzPAMjNOWUvw0SEvxprGx2T7POXwwBYkDwFTr+Bgt1QNyi
zOaa+VmgHbLka1G8VlAA2tZjdcH4YlIXwL4cD49PBgmkIkMSKxSSfAIzUPMoTXnJPsN4qsv0QOyo
LHO3Ze4Im6McmUzHg/7Z8Pyk7BibS2BZQS6W+wXiZXCLaSJgWjNy9OC8//J0kG3Im8+zmY6Hk5Jc
7gaBNz6RxTa5RMDrfEp2zu0XuuW5xaj5fJu5xiaNC8585nAbNVP8iBuvHJ6ZjoNmQRqgzyyw2R3P
G/UxXKu1aWIyihi5OkkZkzdUKpHVmfXDo6ftwq2FWctcFQY67lWhhStmlJGxPhBHu0qSUmjlRaeo
P4jNCiCvGUVC1BUvQhg8FdZKnKtUmfDEW6G5zpCTjNxizF1YyidgsQUi7Ae/qbQnE8XMexvSbPGz
7/Hb83NcAnh4LTJykwB56JIysr3ZzHO8oPuH1sH+1W77cA5SY/2GohFh98pzrMOSGkWJg4ODkuw5
gwNGNfODJi7zLRJ3XXjJ1PKXRgs/nZIr9DNDxG0c4nmQnn8iyfVm/NkoBtYmEi5iuj3xBTKvfAfI
KruS+F6Jb7FlXl0Xb6dKl4P3kNvG4nt4sZlL5uMWuxvdiwJKbfsd7l3Z4QWWagTjJC4J4/5LrMNk
btoOtRCVA5XW8jPA8TA/B7OV1eMjBJNLcEgWn0VWvFAdSHREgzgir2T+c3xvXQP+NcS1ZJeLzzq7
y47rW4tq6K8uBZvSU8oojyJEbnuEuv+Ggec76aNDz3YOVoK/LWvlBn+OT6Fx65R6lH09Smbtag+k
viJxh196Ht4YTOo++REvgANUauEaEU3wBdp8+FHZ7LUFVGztRAXSwt81AcA06TET5orXU3kRnb89
83P6iwZB4gpVjvp8qxfP6vKb7Hv3ogLp4mm2IB6Ugr9YIWd3swfYUYar0KBC9kDdEb/6WEwUQkkJ
Py4jZx7woF6g/y2rMNdqjAaVqFzp/yr9X2X/U4X/n/o/toEYK7GB/K46wMfuf262D/L2Pwe71f0f
z2//s0nlJ+v3Ro5puyih8Ss+UnE51tgJwx2GR5uUdmgKEZgOPlRHxNO2TO60JbsegZm/40UdJYq1
+C5jdu1EpmuqnMZMK2CHvHCdu8zha5wobr14iSeqR97ajdTdJrPXKHgGiEsm8C2OvKnF6aA/JsfD
yei0/0GJ85Tb1LB2WXquDR6XDJjp43AKrSZn+WrdtAaenPRbjbNUG0DF/1X8X8X/VeF74f+u7fCb
nP0+gf9rdzqd/P2frc5+xf/9w/B/JUe+8jHvu83G3O8YWm1iA6feDQ2AT4mArwHuj+kfG+zRzoLl
9q+DDz0lwvxGnF85JEcXZ2f98+NeRjHOc915jkeyBSSFeOwsZzqOwSClYbeHL6o/diT8+xwC504h
pxfvB8D5DaaDo02+tPysy3bnXnKClPazsbGf6Di4ua+ixsdPyDBX4bo2oYtnCJH3Q8YTXblXF2PZ
oTYptslJGXIUz77yhdMKPX8DGBejzVAkhbZ6SpfCkBTNOglLF9eVgy6fypXJItuMf7PP72XdX3PX
r5WcF7AoWEP8HF0sm8eUxGXq7yymXZJ7+qBsfSgw51ebg03EI2ibO7rhoHLrkWK+1rxn7ZNOF4v4
CuUH/GBCZa/G8pJlSCXljHP9I7JVFf9f8f8V///9hrXd+OZtfP37L8026n+r918q+l/R/4r+V+Gb
0v9v+fTLU/Q/JfQfyH+70v9U9L+i/89K/yv/r++R/q9M2zVubNfybv4u+v+Dvd39nP/XbqvTquj/
c4Qt979ob6ZAGIKv8gqTjwKm5lWcKp8WyKcIkluYqJA9P77FR6w/GhnvBmN0csrk8gNvBpUZQg8Y
Zx/x6DMeG5eITUsylvqJF1rxpZl8ucJl2elD52V3FeeLZ+5aiosWr73JF0tdNOMyee+4fAl+qJe8
tC6dxRTqzph/JfUXbXnEuc4Z0Iz3jGSUGPd4UDq0GaC4aroEzxxWV9BOxsBnTs1oDQgnYIC0yCOR
efXYdT3bzl02Xc6DJxwM3Cn6ErG3UrjHA3l3L6HUAzswYT01g/gVejKJ2BinGuHC5ZtN7UU7f5ej
GMtemUFU/mAoi6aqXF7Y6NRKPQfLXkWKc3Ik7W24PpsNZOY99V7JxUtyrhT9egWvTLkzWhHO1FoK
MbCXORSUi0pOMm5EFwFvTSAYdszOmnBJuVhi/sglD0QxR9qp0mQOcJKU9XNjZxCA31vcNZeMq87e
L7PhHqgUIff1JkfDi+O3p/0xGZ5PByfj/nRwHF8NRSbxpbvZyrbeO1TMKvtMMbenENC52277t0Uv
qPjC7laT3did62H+CqqSs0LPZweQG8/p8E6pyWD8bniEF0ptLc1OcTzPmdo+FMbj4njw6vzkk1pQ
Lri2YU1x11/mYbL2SUCR2cGzHu64qUlXp2NGvCFd7CQ01J8AhqADr9lIqbsvHi8hD7o0CvfyJelX
u+39Fj3kXmk3SzuimyfkhX9LWnswKVdeADNRx9tW12G3AzEPRGqgu/SuaZBp5sW8ZbVeHD481s/S
81GD7cvByohzb8GJslqza0i6DImX3n51M85Tm5izyL6m5AuRdsZk3rE5H693/5p7nHM55bmSb6yX
B5G+mLfn88PE5xCY2atDfoLvRRvOgNOlCLtdL2WUkMSxDRCKQaQq0XFNeXWKt1/HJOB0wM6yC7k5
LdcU4U49+TCZDs7yOSW6qSkxeQF6Ii3AkqrFhqQpvFKgT+dDcaSe6ysWzU0gyphACBlHmTG9ZQm6
8NDKoRheZZzNx0+zO+njdILt21h9JsOGZsT5cnmRuMWm5NycR/38ybTphjcIjuRk9dsa/eTjG785
1YKSCb4qWsZTTGGPMtzYmCND4PhOacVUiiAa+pzKAQqv0BOf4mses+V2Khe3qzMux3bX9F9yIMjQ
f6DhF/n3uadlf2bcW0X3e7kask57m+hjfGjOPdQzRUpsG8T4Z/PNYRQc5677WBPM1KUIlFG0QJAv
1WYSio5Xd3EHw4TfjN0MjZDOek29mWXE9Mz93LKnfLl1Q9aqIYYow0gVoqVLXKQkTiZ7Hz9x1+7k
Oq248mTDS64JL/hn1y43mFH0OQmOsalLlJ9VRSOK/u8eXtvHUtld74JWcxML13OFtylg8tUdiRDZ
T94OFcnddOZ4IR1cU/EYn0bxq7AfiVem56ubFq2UJMY/uWM879iZYtEhYa3o5gztYKq7x6tQhSpU
oQpVqEIVqlCFKlShClWoQhWqUIUqVKEKVahCFarwfy78L04oSTYA8AAA
SIMTOFLY_V6_PAYLOAD
cat > "${PACKAGE}/setup.py" <<'PYSETUP'
from setuptools import setup, find_packages
package_name = 'simtofly_control_gui'
setup(name=package_name, version='6.0.0', packages=find_packages(exclude=('test',)),
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                  ('share/' + package_name, ['package.xml'])],
      install_requires=['setuptools'], zip_safe=True, maintainer='SIMTOFLY',
      maintainer_email='user@example.com', description='Modular SIMTOFLY integrated control station',
      license='Apache-2.0', entry_points={'console_scripts': ['control_gui = simtofly_control_gui.control_gui:main']})
PYSETUP
cat > "${PACKAGE}/package.xml" <<'XML'
<?xml version="1.0"?>
<package format="3">
  <name>simtofly_control_gui</name>
  <version>6.0.0</version>
  <description>Modular SIMTOFLY integrated control station.</description>
  <maintainer email="user@example.com">SIMTOFLY</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_python</buildtool_depend>
  <exec_depend>rclpy</exec_depend>
  <exec_depend>geometry_msgs</exec_depend>
  <exec_depend>std_msgs</exec_depend>
  <exec_depend>python3-pyqt5</exec_depend>
  <exec_depend>ros_gz_bridge</exec_depend>
  <exec_depend>mavros</exec_depend>
  <export><build_type>ament_python</build_type></export>
</package>
XML
chmod +x "${PY_PACKAGE}/control_gui.py"
python3 - "${PY_PACKAGE}" <<'CHECK_PY'
import ast
from pathlib import Path
import sys
root=Path(sys.argv[1]); files=sorted(root.rglob('*.py'))
for path in files: ast.parse(path.read_text(encoding='utf-8'),filename=str(path))
print(f'Python syntax validation passed: {len(files)} modules.')
CHECK_PY
source /opt/ros/humble/setup.bash
if [[ -f "${HOME}/gz_ws/install/setup.bash" ]]; then source "${HOME}/gz_ws/install/setup.bash"; fi
cd "${WORKSPACE}"
colcon build --packages-select simtofly_control_gui --symlink-install
echo
echo "===== SIMTOFLY V6.0 INSTALLATION COMPLETE ====="
echo "Stop All Services button: upper-right of the main GUI window."
echo "Shutdown: tracked process groups + SIGTERM/SIGKILL cleanup for listed Gazebo/ArduPilot/ROS processes."
echo "Run:"
echo "  source /opt/ros/humble/setup.bash"
echo "  source ~/gz_ws/install/setup.bash"
echo "  source ~/ros2-ardupilot-sitl-hardware/install/setup.bash"
echo "  ros2 run simtofly_control_gui control_gui"
echo "Logs: ~/.ros/simtofly_control_gui/logs/"
echo "Backup: ${BACKUP_ROOT}"
