# AIT-350W Electric Lift Table — Programmatic ISO CAD & Assembly Suite

Code-driven mechanical engineering CAD pipeline (`Python` + `ezdxf` + `matplotlib`) generating synchronized **1:1 mm AutoCAD-compatible R2010 DXF drawings**, a **single-sheet ISO A1 Master Assembly PDF**, multi-sheet manufacturing drawings, and a 16-item Bill of Materials for a dual-column electric ophthalmic/instrument lift table (`584–1244 mm` stroke range, `136 kg` load capacity).

![Master Assembly Blueprint](AIT-350W_Master_Assembly_OneSheet.png)

## Exploded Isometric View

![Exploded Assembly](sheets/Sheet_02_Exploded_Assembly.png)

## Repository Contents
- `scripts/generate_master_one_sheet.py`: Single-source parametric CAD generator exporting DXF + vector PDF + 200 DPI PNG.
- `cad/*.dxf`: Individual part and assembly DXF drawings (`Part_01` through `Part_06_07`, `AIT-350W_General_Assembly.dxf`, `AIT-350W_Master_Assembly_OneSheet.dxf`).
- `sheets/Sheet_01..05.png`: Multi-sheet orthographic, exploded, column section, and electrical/base detail drawings.
- `AIT-350W_Complete_Engineering_Drawings.pdf`, `AIT-350W_Master_Assembly_OneSheet.pdf`, `AIT-350W_Electric_Lift_Table_Price_Study.pdf`, and interactive `scripts/price_study.html`.

## Usage

```bash
pip install -r requirements.txt
python scripts/generate_master_one_sheet.py
```

## License
[MIT](LICENSE) — Copyright (c) 2026 Mohamed Ahmed Zedan
