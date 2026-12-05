#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
CXX=${CXX:-g++}
rm -f /tmp/esp_out.txt /tmp/uno_out.txt
$CXX -std=c++11 -Wall -Wextra -Werror -pedantic tests/roi_test.cpp -o /tmp/ece_roi && /tmp/ece_roi
$CXX -std=c++11 -Wall -Wextra -Wno-misleading-indentation -Wno-unused-function -Wno-unused-variable -Itests/esp_stubs -IDragRace_ESP32 tests/esp_contract_test.cpp -o /tmp/ece_esp -x c++ && /tmp/ece_esp
$CXX -std=c++11 -Wall -Wextra -Wno-misleading-indentation -Itests/stubs -IDragRace_UNO tests/uno_controller_test.cpp -o /tmp/ece_uno && /tmp/ece_uno
$CXX -std=c++11 -Wall -Wextra -Wno-misleading-indentation -Itests/stubs -IDragRace_UNO tests/uart_contract_test.cpp -o /tmp/ece_uart && /tmp/ece_uart
/tmp/ece_esp parse
$CXX -std=c++11 -Wall -Wextra -Wno-misleading-indentation -Itests/stubs -IDragRace_UNO tests/guide_sim.cpp -o /tmp/ece_sim && /tmp/ece_sim
$CXX -std=c++11 -Wall -Wextra -Wno-misleading-indentation -Itests/stubs -IDragRace_UNO tests/red_leave_test.cpp -o /tmp/ece_rl && /tmp/ece_rl
$CXX -std=c++11 -Wall -Wextra -Wno-misleading-indentation -Wno-unused-function -Itests/esp_stubs -IDragRace_ESP32 -x c++ -fsyntax-only DragRace_ESP32/DragRace_ESP32.ino
python3 - <<'PY2'
from pathlib import Path
import re
text=Path('DragRace_ESP32/DragRace_ESP32.ino').read_text()
match=re.search(r'<script>(.*?)</script>',text,re.DOTALL)
assert match, 'webpage JS not found'
Path('tests/active_ui.js').write_text(match.group(1))
PY2
node --check tests/active_ui.js
python3 tests/check_boot.py
printf 'PASS: logic, closed-loop simulation, UI syntax and both host stub builds. NOT target-hardware builds.\n'
