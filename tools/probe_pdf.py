# -*- coding: utf-8 -*-
"""探查加密 PDF 的元信息与解密可行性。"""
import sys
from pypdf import PdfReader

PDF = "D:/BaiduNetdiskDownload/F32C无刷电机使用手册-2026-07-15.pdf"

reader = PdfReader(PDF)
print("=== 加密信息 ===")
print("is_encrypted:", reader.is_encrypted)
try:
    enc = reader.trailer.get("/Encrypt")
    print("Encrypt dict keys:", list(enc.keys()) if enc else None)
    if enc:
        for k in ("/V", "/R", "/P", "/Filter", "/Length", "/CF", "/StmF", "/StrF", "/EFF"):
            if k in enc:
                print(f"  {k} = {enc[k]}")
except Exception as e:
    print("read enc meta error:", e)

print("页数:", len(reader.pages))

# 尝试一系列密码
passwords = ["", "123456", "f32c", "F32C", "foc", "FOC", "0000", "admin", "password", "1234"]
result = None
for pw in passwords:
    try:
        r = reader.decrypt(pw)
        print(f"decrypt({pw!r}) -> {r}")  # 0=失败 1=user pw 2=owner pw
        if r:
            result = pw
            break
    except Exception as e:
        print(f"decrypt({pw!r}) error:", e)

print("成功密码:", repr(result))

# 试着提取第一页文本
if result is not None:
    try:
        txt = reader.pages[0].extract_text()
        print("=== 第1页文本(前500字) ===")
        print(txt[:500] if txt else "(空)")
    except Exception as e:
        print("extract_text error:", e)
