// Rebuild the editable CFG report from its reviewed Markdown source.
// Usage: node tools/build_cfg_report_docx.js source.md output.docx
const fs = require('fs');
const {
  Document, Packer, Paragraph, TextRun, Table, TableRow, TableCell,
  Header, Footer, AlignmentType, PageOrientation, HeadingLevel,
  BorderStyle, WidthType, ShadingType, PageNumber,
} = require('docx');

const [source, output] = process.argv.slice(2);
if (!source || !output) {
  throw new Error('Usage: node build_cfg_report_docx.js source.md output.docx');
}
if (fs.existsSync(output)) {
  throw new Error(`Refusing to overwrite existing document: ${output}`);
}

const lines = fs.readFileSync(source, 'utf8').replace(/\r\n/g, '\n').split('\n');
const font = 'Microsoft YaHei';
const contentWidth = 14438; // A4 landscape: 16838 - 2 * 1200 DXA margins.
const border = { style: BorderStyle.SINGLE, size: 3, color: 'C8D5E2' };
const borders = { top: border, bottom: border, left: border, right: border };

function clean(value) {
  return value.replace(/`/g, '').replace(/\*\*/g, '').replace(/\[([^\]]+)\]\(([^)]+)\)/g, '$1 ($2)');
}

function run(text, options = {}) {
  return new TextRun({ text: clean(text), font, ...options });
}

function paragraph(text, options = {}) {
  return new Paragraph({
    children: [run(text, { size: 20 })],
    spacing: { after: 120, line: 300 },
    ...options,
  });
}

function widthsFor(columnCount) {
  if (columnCount === 3) return [2900, 5100, 6438];
  if (columnCount === 6) return [1500, 1500, 1900, 1700, 1800, 6038];
  const base = Math.floor(contentWidth / columnCount);
  return Array.from({ length: columnCount }, (_, index) =>
    index === columnCount - 1 ? contentWidth - base * (columnCount - 1) : base);
}

function table(rows) {
  const widths = widthsFor(rows[0].length);
  const tableRows = rows.map((cells, rowIndex) => new TableRow({
    cantSplit: true,
    children: cells.map((value, columnIndex) => new TableCell({
      width: { size: widths[columnIndex], type: WidthType.DXA },
      borders,
      margins: { top: 100, bottom: 100, left: 120, right: 120 },
      shading: rowIndex === 0
        ? { fill: 'DAE8F4', type: ShadingType.CLEAR }
        : rowIndex % 2 === 0
          ? { fill: 'F5F8FB', type: ShadingType.CLEAR }
          : undefined,
      children: [new Paragraph({
        children: [run(value, { size: rowIndex === 0 ? 18 : 17, bold: rowIndex === 0 })],
        spacing: { after: 0, line: 240 },
      })],
    })),
  }));
  return new Table({
    width: { size: contentWidth, type: WidthType.DXA },
    columnWidths: widths,
    rows: tableRows,
  });
}

const children = [];
for (let index = 0; index < lines.length;) {
  const line = lines[index].trim();
  if (!line) { index += 1; continue; }
  if (line.startsWith('|')) {
    const rows = [];
    while (index < lines.length && lines[index].trim().startsWith('|')) {
      const cells = lines[index].trim().slice(1, -1).split('|').map(cell => cell.trim());
      if (!cells.every(cell => /^[-: ]+$/.test(cell))) rows.push(cells);
      index += 1;
    }
    if (rows.some(row => row.length !== rows[0].length)) {
      throw new Error('Markdown table has inconsistent column count');
    }
    children.push(table(rows));
    children.push(new Paragraph({ spacing: { after: 80 } }));
    continue;
  }
  if (line.startsWith('# ')) {
    children.push(new Paragraph({
      children: [run(line.slice(2), { size: 34, bold: true, color: '12344E' })],
      spacing: { after: 180 },
    }));
  } else if (line.startsWith('## ')) {
    children.push(new Paragraph({
      heading: HeadingLevel.HEADING_1,
      children: [run(line.slice(3), { size: 25, bold: true, color: '15577C' })],
      spacing: { before: 280, after: 150 },
      keepNext: true,
    }));
  } else {
    children.push(paragraph(line));
  }
  index += 1;
}

const doc = new Document({
  styles: {
    default: { document: { run: { font, size: 20 } } },
    paragraphStyles: [{
      id: 'Heading1', name: 'Heading 1', basedOn: 'Normal', next: 'Normal',
      quickFormat: true,
      run: { font, size: 25, bold: true, color: '15577C' },
      paragraph: { spacing: { before: 280, after: 150 }, outlineLevel: 0 },
    }],
  },
  sections: [{
    properties: {
      page: {
        size: { width: 11906, height: 16838, orientation: PageOrientation.LANDSCAPE },
        margin: { top: 1000, right: 1200, bottom: 1000, left: 1200 },
      },
    },
    headers: { default: new Header({ children: [new Paragraph({
      alignment: AlignmentType.RIGHT,
      children: [run('AWR2944P CFG 解析｜内部设计参考', { size: 16, color: '678094' })],
    })] }) },
    footers: { default: new Footer({ children: [new Paragraph({
      alignment: AlignmentType.RIGHT,
      children: [run('第 ', { size: 16 }), new TextRun({ children: [PageNumber.CURRENT], size: 16 }), run(' 页', { size: 16 })],
    })] }) },
    children,
  }],
});

Packer.toBuffer(doc).then(buffer => fs.writeFileSync(output, buffer));
