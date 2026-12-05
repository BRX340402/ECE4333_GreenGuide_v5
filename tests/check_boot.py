from pathlib import Path
import re
esp=Path('DragRace_ESP32/DragRace_ESP32.ino').read_text()
assert esp.index('WiFi.mode(WIFI_AP)')<esp.index('initVisionAndLogging();')
assert esp.index('web.begin();')<esp.index('initVisionAndLogging();')
assert 'web.on("/health",HTTP_GET,health);' in esp
assert 'if(!cellsR||!cellsG||!componentQueue||!jpegCache||!logRows||!cameraLog)' in esp
assert 'cameraReady=cameraStart();' in esp
assert 'WIFI_NAME="ECE4333_GREENRED"' in esp
assert 'EXPECT_UNO_UV=63' in esp
# restored web features
for route in ('"/gyro"','"/gyrosign"','"/framesize"','"/map.svg"','"/camera.csv"','"/log.csv"'):
    assert route in esp, route
page=esp[esp.index('const char PAGE[]'):esp.index('void sendPage()')]
for text in ('Apply resolution','Zero heading and position','Re-measure gyro bias','id="gchip"','id="rchip"','id="gbox"','id="rbox"'):
    assert text in page, text
# the web page must be English only (no CJK characters anywhere in the sketch or the page)
assert not re.search(r'[㐀-鿿＀-￯]',esp), 'non-English characters in ESP32 sketch'
uno=Path('DragRace_UNO/DragRace_UNO.ino').read_text()
assert not re.search(r'[㐀-鿿]',uno)
assert 'US_TRIG_PIN' not in uno and 'pulseIn' not in uno, 'ultrasonic must not be used'
assert 'LINE_LEFT_PIN' not in uno, 'IR line sensors must not be used'
print('AP startup-before-camera, health, gyro / resolution / detection UI present, English only, no sonar/IR: PASS')
# web responsiveness (the "NetworkError" fix): heavy work must never run in the web server's thread
assert 'WebServer preview(81)' in esp and 'xTaskCreatePinnedToCore(previewTask' in esp
assert 'xTaskCreatePinnedToCore(captureTask' in esp
loop=esp[esp.index('void loop(){'):]
assert 'captureAndClassify()' not in loop, 'capture must not run in loop()'
assert 'Serial2.printf' not in esp and 'Serial2.println' not in esp, 'all Uno writes must go through sendUno()'
assert ':81/frame' in page and 'setInterval' not in page, 'preview from port 81, polls must not overlap'
assert 'WiFi.setSleep(false)' in esp
print('capture + preview in own tasks, serialized UART writes, non-overlapping page polls: PASS')
assert 'GYRO_SIGN_WRONG' in uno and 'INVERTED' in esp
print('gyro direction guard present: PASS')
