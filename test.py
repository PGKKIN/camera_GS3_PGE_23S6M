import PySpin
import time
import sys

if sys.stdout.encoding.lower() != 'utf-8':
    try:
        sys.stdout.reconfigure(encoding='utf-8')
    except Exception:
        pass

NUM_FRAMES = 30  # Number of frames to test FPS

def test_software_trigger():
    system = PySpin.System.GetInstance()
    cam_list = system.GetCameras()
    if cam_list.GetSize() == 0:
        print("ไม่พบกล้อง GS3 กรุณาตรวจสอบสาย LAN และไฟเลี้ยงกล้อง")
        cam_list.Clear()
        system.ReleaseInstance()
        return

    cam = cam_list[0]
    cam.Init()
    nodemap = cam.GetNodeMap()

    try:
        # 1. ตั้งค่า Acquisition Mode เป็น Continuous
        node_acq_mode = PySpin.CEnumerationPtr(nodemap.GetNode("AcquisitionMode"))
        if PySpin.IsWritable(node_acq_mode):
            node_acq_mode.SetIntValue(node_acq_mode.GetEntryByName("Continuous").GetValue())

        # 2. ปิด Trigger Mode ชั่วคราวเพื่อตั้งค่า Resolution และ Source
        node_trigger_mode = PySpin.CEnumerationPtr(nodemap.GetNode("TriggerMode"))
        if PySpin.IsWritable(node_trigger_mode):
            node_trigger_mode.SetIntValue(node_trigger_mode.GetEntryByName("Off").GetValue())

        # 3. ตั้งค่า Resolution (Center Crop ROI) เป็น 1024 x 768
        node_offset_x = PySpin.CIntegerPtr(nodemap.GetNode("OffsetX"))
        node_offset_y = PySpin.CIntegerPtr(nodemap.GetNode("OffsetY"))
        node_width = PySpin.CIntegerPtr(nodemap.GetNode("Width"))
        node_height = PySpin.CIntegerPtr(nodemap.GetNode("Height"))

        # Reset Offsets to 0 first
        if PySpin.IsWritable(node_offset_x):
            node_offset_x.SetValue(0)
        if PySpin.IsWritable(node_offset_y):
            node_offset_y.SetValue(0)

        sensor_max_w = node_width.GetMax() if PySpin.IsReadable(node_width) else 1920
        sensor_max_h = node_height.GetMax() if PySpin.IsReadable(node_height) else 1200

        target_width = 1024
        target_height = 768

        if PySpin.IsWritable(node_width):
            width_inc = node_width.GetInc() if node_width.GetInc() > 0 else 1
            target_width = min(target_width, sensor_max_w)
            target_width = (target_width // width_inc) * width_inc
            node_width.SetValue(target_width)

        if PySpin.IsWritable(node_height):
            height_inc = node_height.GetInc() if node_height.GetInc() > 0 else 1
            target_height = min(target_height, sensor_max_h)
            target_height = (target_height // height_inc) * height_inc
            node_height.SetValue(target_height)

        # Center Crop Offsets
        if PySpin.IsWritable(node_offset_x):
            inc_x = node_offset_x.GetInc() if node_offset_x.GetInc() > 0 else 1
            center_x = ((sensor_max_w - node_width.GetValue()) // 2 // inc_x) * inc_x
            node_offset_x.SetValue(center_x)

        if PySpin.IsWritable(node_offset_y):
            inc_y = node_offset_y.GetInc() if node_offset_y.GetInc() > 0 else 1
            center_y = ((sensor_max_h - node_height.GetValue()) // 2 // inc_y) * inc_y
            node_offset_y.SetValue(center_y)

        print(f"Setting Centered Resolution to: {node_width.GetValue()} x {node_height.GetValue()} at ({node_offset_x.GetValue()}, {node_offset_y.GetValue()})")

        # 4. ตั้ง Trigger Selector เป็น FrameStart
        node_trigger_selector = PySpin.CEnumerationPtr(nodemap.GetNode("TriggerSelector"))
        node_trigger_selector.SetIntValue(node_trigger_selector.GetEntryByName("FrameStart").GetValue())

        # 5. ตั้ง Trigger Source เป็น Software
        node_trigger_source = PySpin.CEnumerationPtr(nodemap.GetNode("TriggerSource"))
        node_trigger_source.SetIntValue(node_trigger_source.GetEntryByName("Software").GetValue())

        # 6. เปิด Trigger Mode เป็น On
        node_trigger_mode.SetIntValue(node_trigger_mode.GetEntryByName("On").GetValue())

        # 6. ตั้ง Buffer Handling เป็น NewestOnly (ป้องกันบัฟเฟอร์ค้าง)
        s_nodemap = cam.GetTLStreamNodeMap()
        node_buf = PySpin.CEnumerationPtr(s_nodemap.GetNode("StreamBufferHandlingMode"))
        if PySpin.IsWritable(node_buf):
            node_buf.SetIntValue(node_buf.GetEntryByName("NewestOnly").GetValue())

        # 7. เริ่ม Acquisition
        cam.BeginAcquisition()
        node_software_trigger = PySpin.CCommandPtr(nodemap.GetNode("TriggerSoftware"))

        # ยิง Warm-up Trigger 1 เฟรมแรกเพื่อให้ Sensor พร้อม
        node_software_trigger.Execute()
        warmup_img = cam.GetNextImage(2000)
        warmup_img.Release()

        print(f"กำลังทดสอบยิง Software Trigger ต่อเนื่องจำนวน {NUM_FRAMES} เฟรม...")
        start_time = time.perf_counter()

        for i in range(NUM_FRAMES):
            # ยิง Trigger จาก Host PC
            node_software_trigger.Execute()
            
            # รอรับภาพ (timeout 2000ms)
            image_result = cam.GetNextImage(2000)
            if image_result.IsIncomplete():
                print(f"เฟรมที่ {i+1} ข้อมูลไม่สมบูรณ์ (status: {image_result.GetImageStatus()})")
            image_result.Release()

        end_time = time.perf_counter()
        total_time = end_time - start_time
        fps = NUM_FRAMES / total_time

        print("=" * 45)
        print(f"[OK] Captured {NUM_FRAMES} frames successfully.")
        print(f"Total time elapsed: {total_time:.3f} seconds")
        print(f"Software Trigger Speed: {fps:.2f} FPS")
        print("=" * 45)

    except PySpin.SpinnakerException as ex:
        print(f"เกิดข้อผิดพลาด: {ex}")
    finally:
        # Cleanup อย่างปลอดภัย
        try:
            if cam.IsStreaming():
                cam.EndAcquisition()
        except Exception:
            pass
        
        try:
            # คืนค่า Trigger Mode เป็น Off
            node_trigger_mode = PySpin.CEnumerationPtr(nodemap.GetNode("TriggerMode"))
            if PySpin.IsWritable(node_trigger_mode):
                node_trigger_mode.SetIntValue(node_trigger_mode.GetEntryByName("Off").GetValue())
        except Exception:
            pass

        cam.DeInit()
        del cam
        cam_list.Clear()
        system.ReleaseInstance()

if __name__ == "__main__":
    test_software_trigger()

