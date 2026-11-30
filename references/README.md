# Hardware references

| Collection | Contents |
| --- | --- |
| [Phaser radar](phaser-radar/README.md) | Analog Devices PDFs, searchable text extracts, the CN0566 BOM, and examples from the original fork. |
| [Ghetto GNC](ghetto-gnc/README.md) | DA40 NG references, sensor documentation, board guides, and display examples. |

File references under the project or hardware family they apply to. Keep vendor originals and source links together, and record the version or revision when known. For PDF text extraction, install PyMuPDF and run the shared utility from the repository root.

```sh
python -m pip install PyMuPDF
python tools/read_pdf.py references/phaser-radar/datasheets/cn0566.pdf 1
```
