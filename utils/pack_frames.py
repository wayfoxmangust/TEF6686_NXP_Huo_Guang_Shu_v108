#!/usr/bin/env python3
# Упаковка кадров JPEG в файл ролика для ESP32.
# Формат: [4 байта длины кадра, little-endian][JPEG-кадр] — и так до конца.
# Запуск: python3 pack_frames.py frames/*.jpg t1.vid

import sys
import struct

def main():
    if len(sys.argv) < 3:
        print("Использование: python3 pack_frames.py frames/*.jpg out.vid")
        sys.exit(1)

    files = sys.argv[1:-1]
    out_path = sys.argv[-1]

    total = 0
    with open(out_path, "wb") as out:
        for f in files:
            data = open(f, "rb").read()
            out.write(struct.pack("<I", len(data)))
            out.write(data)
            total += 1
            print(f"{f}: {len(data)} байт")

    print(f"Кадров: {total}, итоговый размер: {__import__('os').path.getsize(out_path)} байт")

if __name__ == "__main__":
    main()
