# Project-Drone-Firmware (`drone_kit`)

MicroPython Library สำหรับบอร์ด ESP32 บนเฟรม PCB โดรน เพื่อใช้ฝึกเขียนโปรแกรมควบคุมการบินและเรียนรู้โครงสร้างโมดูล (`config`, `pid`, `control`, `safety`, `imu`, `motor_ctrl`, `flight`)

> คำเตือน: ถอดใบพัดออกทุกครั้งก่อนเชื่อมต่อไฟเลี้ยงหรือรันโค้ดที่เกี่ยวข้องกับมอเตอร์

## การติดตั้งบนบอร์ด ESP32 (ผ่าน mip)

เชื่อมต่อบอร์ด ESP32 กับ Wi-Fi ที่มีอินเทอร์เน็ต แล้วพิมพ์ในช่อง Shell ของ Thonny:

```python
import mip
mip.install("github:TOSSAPON-SKN2005/Project-Drone-Firmware")