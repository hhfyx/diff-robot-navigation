# -*- coding: utf-8 -*-
"""后处理：删除每节末尾的空段落（它承载 sectPr），并把 sectPr 挂到前一段上。

原因：python-docx 的 add_section() 在节末尾生成一个只含 sectPr 的空段落。
当该节内容恰好排满一页时，这个空段落会被挤到下一页，形成只有页眉页码的空白页。
做法：把 sectPr 从空段落移到它的前一个兄弟段落（正文段落）的 pPr 末尾，
      再删掉那个空段落。
"""

import io
import sys

from docx import Document
from docx.oxml.ns import qn

sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8")

P = sys.argv[1] if len(sys.argv) > 1 else None
if not P:
    import glob
    P = glob.glob(r"D:\git\机器人\论文\*.docx")[0]

doc = Document(P)
body = doc.element.body
moved = 0
failed = 0

for el in list(body.iterchildren()):
    if not el.tag.endswith("}p"):
        continue
    pPr = el.find(qn("w:pPr"))
    if pPr is None:
        continue
    sp = pPr.find(qn("w:sectPr"))
    if sp is None:
        continue
    # 该段落是否有文字？
    txt = "".join(t.text or "" for t in el.iter(qn("w:t"))).strip()
    if txt:
        continue  # 有文字就保留（罕见）
    prev = el.getprevious()
    if prev is None or not prev.tag.endswith("}p"):
        failed += 1
        continue
    prev_pPr = prev.find(qn("w:pPr"))
    if prev_pPr is None:
        from docx.oxml import OxmlElement
        prev_pPr = OxmlElement("w:pPr")
        prev.insert(0, prev_pPr)
    # 从本段 pPr 移除 sectPr，加入前一段 pPr 末尾
    pPr.remove(sp)
    prev_pPr.append(sp)
    # 删除空段落
    body.remove(el)
    moved += 1

doc.save(P)
print("移动 sectPr 并删除空段落:", moved, " 失败:", failed)

# 校验
chk = Document(P)
b2 = chk.element.body
left = 0
for el in b2.iterchildren():
    if el.tag.endswith("}p"):
        pPr = el.find(qn("w:pPr"))
        if pPr is not None and pPr.find(qn("w:sectPr")) is not None:
            txt = "".join(t.text or "" for t in el.iter(qn("w:t"))).strip()
            if not txt:
                left += 1
print("剩余空 sectPr 段落:", left)
