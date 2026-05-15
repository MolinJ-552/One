import fitz
import sys

doc = fitz.open(sys.argv[1])
with open('dump.txt', 'w', encoding='utf-8') as f:
    for page in doc:
        f.write(page.get_text("text"))
