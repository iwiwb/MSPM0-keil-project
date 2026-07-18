# -*- coding: utf-8 -*-
"""提取加密 PDF 全文文本（空密码解密），保存为 UTF-8 文本文件。"""
import sys
import io

# 强制 stdout 用 UTF-8，避免 Windows GBK 控制台乱码
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8", errors="replace")

from pypdf import PdfReader

PDF = "D:/BaiduNetdiskDownload/F32C无刷电机使用手册-2026-07-15.pdf"
OUT = "c:/Users/iwiwb/Desktop/26diansai/M0_Templant_FreeRTOS/docs/f32c_manual_extracted.txt"

reader = PdfReader(PDF)
assert reader.is_encrypted, "PDF 未加密？"
r = reader.decrypt("")
print(f"[decrypt('')] -> {r}  (1=user pw ok, 2=owner pw ok)")
if not r:
    sys.exit("空密码解密失败")

n = len(reader.pages)
print(f"[页数] {n}")

all_text = []
all_text.append(f"# F32C 无刷电机使用手册 文本提取\n")
all_text.append(f"# 源文件: {PDF}\n")
all_text.append(f"# 加密: /V 4 /R 4 /P -12 /Length 128 (空密码解密)\n")
all_text.append(f"# 总页数: {n}\n")
all_text.append("=" * 80 + "\n\n")

total_chars = 0
empty_pages = []
for i in range(n):
    page = reader.pages[i]
    try:
        t = page.extract_text() or ""
    except Exception as e:
        t = f"[提取错误: {e}]"
    total_chars += len(t)
    if not t.strip():
        empty_pages.append(i + 1)
    all_text.append(f"\n{'='*80}\n--- 第 {i+1} 页 ---\n{'='*80}\n")
    all_text.append(t)
    all_text.append("\n")

content = "".join(all_text)

# 保存为 UTF-8
with open(OUT, "w", encoding="utf-8") as f:
    f.write(content)

print(f"[已保存] {OUT}")
print(f"[总字符数] {total_chars}")
print(f"[空白页] {empty_pages if empty_pages else '无'}")

# 打印全文到控制台（UTF-8）
print("\n" + "=" * 80)
print("全文如下：")
print("=" * 80)
print(content)
