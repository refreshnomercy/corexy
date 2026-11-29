"""亚博 K230：三子棋 YOLOv8n 数据集一键采图脚本（兼容 CanMV K230 RGB565 保存）。

用法：
1. 在 CanMV IDE 打开并运行本脚本。
2. 自动优先写入 /sdcard/chess_yolo_ds（若无 SD 卡则自动回退到 /data/chess_yolo_ds）。
3. 每 2.5 秒自动拍一张无叠加文字的 640x480 原始彩图（优先 JPEG，不支持则自动存 BMP）。
4. 拍满 MAX_IMAGES 后自动结束，通过 IDE 或读卡器把目录拷回电脑即可。
"""
import gc
import os
import sys
import time
from media.sensor import Sensor, CAM_CHN_ID_0
from media.display import Display
from media.media import MediaManager

# ===== 采集参数 =====
SENSOR_ID = 2
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
HMIRROR = True
VFLIP = True
DISPLAY_MODE = "LCD"          # LCD = 板载屏 + IDE；IDE = 仅 IDE
WARMUP_FRAMES = 25

CANDIDATE_DIRS = ("/sdcard/chess_yolo_ds", "/data/chess_yolo_ds")
CAPTURE_INTERVAL_MS = 2500    # 每 2.5 秒自动拍 1 张
MAX_IMAGES = 100              # 拍满 100 张自动结束
JPEG_QUALITY = 90
# ====================


def pick_writable_dir():
    for d in CANDIDATE_DIRS:
        try:
            try:
                os.stat(d)
            except OSError:
                os.mkdir(d)
            # 写入测试文件验证目录确实可写
            test_f = d + "/._test"
            with open(test_f, "wb") as f:
                f.write(b"ok")
            os.remove(test_f)
            return d
        except Exception as exc:
            print("DIR SKIP %s: %s" % (d, exc))
    return None


def next_start_index(path):
    mx = 0
    try:
        for fn in os.listdir(path):
            if fn.startswith("img_") and (fn.endswith(".jpg") or fn.endswith(".bmp")):
                try:
                    n = int(fn[4:-4])
                    if n > mx:
                        mx = n
                except ValueError:
                    pass
    except OSError:
        pass
    return mx + 1


def save_clean_image(img, save_dir, idx):
    """兼容不同 CanMV K230 固件：优先保存紧凑 JPG，不支持则自动保存无损 BMP。"""
    stem = "%s/img_%04d" % (save_dir, idx)
    # 方式 1：to_jpeg / compress 写入 .jpg（体积小 ~40KB）
    for method in ("to_jpeg", "compress"):
        fn = getattr(img, method, None)
        if fn is not None:
            try:
                buf = fn(quality=JPEG_QUALITY)
                fpath = stem + ".jpg"
                with open(fpath, "wb") as f:
                    f.write(buf)
                return fpath
            except Exception:
                pass
    # 方式 2：直接 save .bmp（CanMV K230 RGB565 原生最稳）
    fpath = stem + ".bmp"
    img.save(fpath)
    return fpath


def cleanup(sensor, display_ready, media_ready):
    for fn in ([sensor.stop] if sensor is not None else []) + ([Display.deinit] if display_ready else []):
        try:
            fn()
        except Exception as exc:
            print("CLEANUP:", exc)
    try:
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
    except Exception:
        pass
    if media_ready:
        try:
            MediaManager.deinit()
        except Exception as exc:
            print("CLEANUP:", exc)


def main():
    save_dir = pick_writable_dir()
    if save_dir is None:
        print("ERROR: Neither /sdcard nor /data is writable! Check SD card.")
        return
    idx = next_start_index(save_dir)
    saved = 0
    sensor = None
    display_ready = media_ready = False
    try:
        print("CAPTURE START -> %s (start=%04d, target=%d)" % (save_dir, idx, MAX_IMAGES))
        sensor = Sensor(id=SENSOR_ID)
        sensor.reset()
        sensor.set_framesize(width=FRAME_WIDTH, height=FRAME_HEIGHT, chn=CAM_CHN_ID_0)
        sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)
        sensor.set_hmirror(HMIRROR)
        sensor.set_vflip(VFLIP)
        display_type = Display.ST7701 if DISPLAY_MODE == "LCD" else Display.VIRT
        Display.init(display_type, width=FRAME_WIDTH, height=FRAME_HEIGHT, to_ide=True)
        display_ready = True
        MediaManager.init()
        media_ready = True
        sensor.run()

        frame = 0
        last_cap = time.ticks_ms()
        flash_until = 0
        last_err = ""
        while True:
            os.exitpoint()
            img = sensor.snapshot(chn=CAM_CHN_ID_0)
            frame += 1
            now = time.ticks_ms()

            if frame > WARMUP_FRAMES and saved < MAX_IMAGES:
                elapsed = time.ticks_diff(now, last_cap)
                if elapsed >= CAPTURE_INTERVAL_MS:
                    try:
                        fpath = save_clean_image(img, save_dir, idx)
                        idx += 1
                        saved += 1
                        last_err = ""
                        flash_until = now + 220
                        print("SAVED [%d/%d]: %s" % (saved, MAX_IMAGES, fpath))
                        if saved >= MAX_IMAGES:
                            print("CAPTURE COMPLETE! Total=%d saved in %s" % (saved, save_dir))
                    except Exception as exc:
                        last_err = str(exc)
                        print("SAVE ERR:", exc)
                    last_cap = now

            img.draw_rectangle(0, 0, FRAME_WIDTH, 24, color=(0, 0, 0), fill=True)
            if last_err:
                hdr = "SAVE ERR: %s" % last_err[:42]
                col = (255, 80, 80)
            elif saved >= MAX_IMAGES:
                hdr = "DONE! %d/%d -> %s" % (saved, MAX_IMAGES, save_dir)
                col = (0, 255, 120)
            elif frame <= WARMUP_FRAMES:
                hdr = "WARMUP %d/%d..." % (frame, WARMUP_FRAMES)
                col = (255, 220, 0)
            else:
                rem = max(0.0, (CAPTURE_INTERVAL_MS - time.ticks_diff(now, last_cap)) / 1000.0)
                hdr = "CAP %d/%d | NEXT: %.1fs | %s" % (saved, MAX_IMAGES, rem, save_dir)
                col = (0, 255, 255)
            img.draw_string_advanced(6, 3, 14, hdr, color=col)

            if time.ticks_diff(flash_until, now) > 0:
                img.draw_rectangle(4, 26, FRAME_WIDTH - 8, FRAME_HEIGHT - 30, color=(0, 255, 0), thickness=4)

            Display.show_image(img)
            if frame % 30 == 0:
                gc.collect()
    except KeyboardInterrupt:
        print("CAPTURE STOPPED: saved=%d" % saved)
    except Exception as exc:
        sys.print_exception(exc)
        raise
    finally:
        cleanup(sensor, display_ready, media_ready)


if __name__ == "__main__":
    main()
