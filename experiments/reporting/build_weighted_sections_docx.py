#!/usr/bin/env python3
"""Build the revised manuscript sections 3.2 and 4 as a self-contained DOCX."""
import csv
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZipFile, ZIP_DEFLATED


ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / 'reports/dynamic_dmap_weighted_sections_20261202.docx'
TOP5 = ROOT / 'runs/overall_top5_20261123_001'
WEIGHTED = ROOT / 'runs/weighted25_cross_dataset_20261202_001/comparison/summary.json'

W = 'http://schemas.openxmlformats.org/wordprocessingml/2006/main'
R = 'http://schemas.openxmlformats.org/officeDocument/2006/relationships'
P = 'http://schemas.openxmlformats.org/package/2006/relationships'
C = 'http://schemas.openxmlformats.org/package/2006/content-types'
CP = 'http://schemas.openxmlformats.org/package/2006/metadata/core-properties'
DC = 'http://purl.org/dc/elements/1.1/'
DCT = 'http://purl.org/dc/terms/'
XSI = 'http://www.w3.org/2001/XMLSchema-instance'
ET.register_namespace('w', W)
ET.register_namespace('r', R)


def w(name):
    return '{' + W + '}' + name


def sub(parent, name, attrs=None):
    return ET.SubElement(parent, w(name), {w(k): str(v) for k, v in (attrs or {}).items()})


def xml(root):
    return ET.tostring(root, encoding='utf-8', xml_declaration=True)


def paragraph(parent, text='', style='Normal', align=None, keep_next=False):
    p = sub(parent, 'p')
    ppr = sub(p, 'pPr')
    if style:
        sub(ppr, 'pStyle', {'val': style})
    if align:
        sub(ppr, 'jc', {'val': align})
    if keep_next:
        sub(ppr, 'keepNext')
    run = sub(p, 'r')
    t = sub(run, 't')
    t.text = str(text)
    return p


def table(parent, headers, rows, widths, numeric_first=False):
    assert len(headers) == len(widths)
    tbl = sub(parent, 'tbl')
    pr = sub(tbl, 'tblPr')
    sub(pr, 'tblW', {'w': sum(widths), 'type': 'dxa'})
    sub(pr, 'tblLayout', {'type': 'fixed'})
    borders = sub(pr, 'tblBorders')
    for edge in ('top', 'left', 'bottom', 'right', 'insideH', 'insideV'):
        sub(borders, edge, {'val': 'single', 'sz': 4, 'color': 'C7D1DC'})
    margins = sub(pr, 'tblCellMar')
    for edge in ('top', 'bottom', 'left', 'right'):
        sub(margins, edge, {'w': 70, 'type': 'dxa'})
    grid = sub(tbl, 'tblGrid')
    for width in widths:
        sub(grid, 'gridCol', {'w': width})
    for row_index, values in enumerate([headers, *rows]):
        assert len(values) == len(headers)
        tr = sub(tbl, 'tr')
        trpr = sub(tr, 'trPr')
        sub(trpr, 'cantSplit')
        if row_index == 0:
            sub(trpr, 'tblHeader', {'val': 1})
        for col, (value, width) in enumerate(zip(values, widths)):
            tc = sub(tr, 'tc')
            tcpr = sub(tc, 'tcPr')
            sub(tcpr, 'tcW', {'w': width, 'type': 'dxa'})
            sub(tcpr, 'vAlign', {'val': 'center'})
            if row_index == 0:
                sub(tcpr, 'shd', {'fill': 'DCEAF5'})
            elif row_index % 2 == 0:
                sub(tcpr, 'shd', {'fill': 'F5F8FB'})
            if row_index > 0 and values[0] == '4개 평균':
                sub(tcpr, 'shd', {'fill': 'E8F2EB'})
            p = paragraph(tc, value, 'TableText', 'center' if col or numeric_first else 'left')
            if row_index == 0:
                for run in p.findall(w('r')):
                    rpr = sub(run, 'rPr')
                    sub(rpr, 'b')
    paragraph(parent, '', 'TableGap')


def add_style(styles, style_id, name, size, bold=False, italic=False,
              space_before=0, space_after=90, line=270, keep_next=False):
    st = sub(styles, 'style', {'type': 'paragraph', 'styleId': style_id})
    sub(st, 'name', {'val': name})
    ppr = sub(st, 'pPr')
    sub(ppr, 'spacing', {'before': space_before, 'after': space_after, 'line': line, 'lineRule': 'auto'})
    if keep_next:
        sub(ppr, 'keepNext')
    rpr = sub(st, 'rPr')
    sub(rpr, 'rFonts', {'ascii': 'Calibri', 'hAnsi': 'Calibri', 'eastAsia': 'Malgun Gothic'})
    sub(rpr, 'sz', {'val': size})
    sub(rpr, 'szCs', {'val': size})
    sub(rpr, 'lang', {'val': 'ko-KR', 'eastAsia': 'ko-KR'})
    if bold:
        sub(rpr, 'b')
    if italic:
        sub(rpr, 'i')


def styles_xml():
    root = ET.Element(w('styles'))
    add_style(root, 'Normal', 'Normal', 21, space_after=110, line=310)
    add_style(root, 'Title', 'Title', 34, bold=True, space_after=240, line=400, keep_next=True)
    add_style(root, 'Heading1', 'Heading 1', 29, bold=True, space_before=290,
              space_after=130, line=360, keep_next=True)
    add_style(root, 'Heading2', 'Heading 2', 24, bold=True, space_before=220,
              space_after=100, line=300, keep_next=True)
    add_style(root, 'Caption', 'Caption', 19, bold=True, space_before=160,
              space_after=70, line=250, keep_next=True)
    add_style(root, 'Note', 'Note', 18, space_after=80, line=260)
    add_style(root, 'Equation', 'Equation', 21, space_before=80, space_after=100, line=300)
    add_style(root, 'TableText', 'Table Text', 17, space_after=0, line=220)
    add_style(root, 'TableGap', 'Table Gap', 6, space_after=40, line=90)
    return xml(root)


def csv_rows(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def original_methods():
    # Values supplied in the manuscript draft; kept separately from local D-Map scores.
    return {
        'KITTI 00': [
            ('Removert', 99.44, 41.53, 64.26, 58.59),
            ('ERASOR', 66.70, 98.54, 81.07, 79.55),
            ('OctoMap', 68.05, 99.69, 82.37, 80.89),
            ('OctoMap-G', 85.92, 98.88, 92.17, 91.94),
            ('OctoMap-FG', 93.06, 98.67, 95.83, 95.79),
            ('DeFlow', 99.43, 81.68, 90.12, 89.69),
        ],
        'KITTI 05': [
            ('Removert', 99.42, 22.28, 47.06, 36.40),
            ('ERASOR', 69.40, 99.06, 82.92, 81.62),
            ('OctoMap', 66.28, 99.24, 81.10, 79.48),
            ('OctoMap-G', 86.15, 98.46, 92.10, 91.89),
            ('OctoMap-FG', 93.54, 92.48, 93.01, 93.01),
            ('DeFlow', 99.48, 50.85, 71.13, 67.30),
        ],
        'AV2': [
            ('Removert', 98.97, 31.16, 55.53, 47.40),
            ('ERASOR', 79.15, 98.93, 88.49, 87.94),
            ('OctoMap', 69.04, 97.50, 82.04, 80.84),
            ('OctoMap-G', 77.96, 87.03, 82.37, 82.25),
            ('OctoMap-FG', 81.51, 83.56, 82.53, 82.52),
            ('DeFlow', 99.54, 30.22, 54.85, 46.36),
        ],
        'Semindoor': [
            ('Removert', 99.96, 12.15, 34.85, 21.67),
            ('ERASOR', 94.90, 66.26, 79.30, 78.03),
            ('OctoMap', 88.97, 82.18, 85.51, 85.44),
            ('OctoMap-G', 94.95, 73.95, 83.80, 83.15),
            ('OctoMap-FG', 96.79, 73.50, 84.34, 83.55),
            ('DeFlow', 99.85, 2.02, 14.19, 3.95),
        ],
        '4개 평균': [
            ('Removert', 99.45, 26.78, 50.43, 41.01),
            ('ERASOR', 77.54, 90.70, 82.94, 81.79),
            ('OctoMap', 73.09, 94.65, 82.76, 81.66),
            ('OctoMap-G', 86.24, 89.58, 87.61, 87.31),
            ('OctoMap-FG', 91.23, 87.05, 88.93, 88.72),
            ('DeFlow', 99.57, 41.19, 57.57, 51.83),
        ],
    }


def document_xml():
    top5 = csv_rows(TOP5 / 'top5_summary.csv')
    detail = csv_rows(TOP5 / 'top5_by_dataset.csv')
    report = json.loads(WEIGHTED.read_text())
    assert report['status'] == 'complete' and len(report['per_dataset']) == 4
    old_mean, new_mean = report['equal_dataset_means']
    for metric in ('SA', 'DA', 'AA', 'HA'):
        assert math.isclose(sum(x['count2_' + metric] for x in report['per_dataset']) / 4,
                            old_mean[metric], abs_tol=1e-10)
        assert math.isclose(sum(x['weighted25_' + metric] for x in report['per_dataset']) / 4,
                            new_mean[metric], abs_tol=1e-10)
    root = ET.Element(w('document'))
    body = sub(root, 'body')
    paragraph(body, 'Dynamic D-Map: 수정된 3.2절 및 4장', 'Title')

    paragraph(body, '3.2 광선 통과율 가중 자유공간 증거의 누적과 초기화', 'Heading1')
    paragraph(body, '후보 occupied voxel에 대해 실제 LiDAR 광선이 voxel을 통과하고, 그 광선의 관측 깊이 d_obs가 voxel의 광선 출구 거리 t_exit보다 여윳값 δ만큼 더 클 때 유효한 자유공간 증거로 판단한다(d_obs > t_exit + δ). FOV 밖이거나 유효한 depth가 없거나, 광선이 voxel과 교차하지 않거나, 관측점이 충분히 뒤에 있지 않은 경우에는 해당 스캔에서 증거를 더하지 않는다.')
    paragraph(body, '유효한 광선의 voxel 내부 실제 통과 길이를 L_v = t_exit − t_entry라 한다. 동일한 광선 방향 d에서 voxel을 끝까지 통과할 때 가능한 최대 길이 L_max를 기준으로 통과율 가중치 w_v를 정한다. 한 변의 길이가 s인 정육면체 voxel에서는 L_max = s / max(|d_x|, |d_y|, |d_z|)이다.')
    paragraph(body, 'w_v = min(1, max(0, L_v / L_max)),     S_v ← S_v + w_v', 'Equation', 'center')
    paragraph(body, '각 occupied voxel에는 스캔당 최대 한 번의 가중 증거를 반영한다. 누적 자유공간 증거 점수 S_v가 임계값 T 이상이 되면 occupied map에서 voxel과 증거 상태를 함께 삭제한다. 기존 방법의 “유효한 miss마다 count를 1 증가시키고 C 이상이면 삭제”하는 규칙을 통과 길이에 비례한 점수 누적으로 대체한 것이다.')
    paragraph(body, '증거가 없는 스캔에서는 점수를 유지한다. 다만 같은 voxel에서 새로운 hit가 확인되면 점수를 초기화하며, 마지막 유효 증거가 누적된 시각으로부터 5초를 초과해도 점수를 초기화한다. 본 가중 실험에서는 T = 2.5를 사용하였다.')

    paragraph(body, '4 Experiment and Evaluation', 'Heading1')
    paragraph(body, '4.1 실험 구성과 평가 지표', 'Heading2')
    paragraph(body, '실험 구성은 KTH-RPL의 DynamicMap_Benchmark [4, 5]를 참고하였다. KITTI 00, KITTI 05, Argoverse 2(AV2), Semindoor의 네 데이터셋을 사용하였다. 먼저 기존 count 기반 Dynamic D-Map에서 삭제 검사 반경 R, 임계 count C, 관측 깊이 여윳값 δ를 변화시켰다. 이어 대표 설정 R = 20 m, δ = 0.20 m, C = 2와 광선 통과율 가중 방식의 R = 20 m, δ = 0.20 m, T = 2.5를 비교하였다. 두 방식 모두 지도 해상도는 0.1 m이며, 점유 voxel의 입력 거리는 최대 50 m로 설정하였다. R은 기존 voxel의 삭제 검사 범위이며 GT 평가 범위에는 적용하지 않았다.')
    paragraph(body, '공개 벤치마크 평가 도구 [6]는 최종 점군과 정답 점 사이의 최근접 거리로 보존·제거 여부를 판정한다. 본 실험에서는 최종 지도 출력이 occupied voxel 중심이므로 다른 판정 규칙을 사용하였다. 각 GT 점을 지도와 동일한 0.1 m 격자의 voxel로 변환하고, 그 voxel이 최종 occupied map에 존재하면 보존, 존재하지 않으면 제거로 판정하였다. 제공된 전체 GT 점을 평가하며 별도의 ROI나 최근접 거리 허용오차는 적용하지 않았다. 중복된 GT 점과 static·dynamic 라벨이 같은 voxel에 함께 있는 경우에도 원래 GT 점을 각각 집계하였다.')
    paragraph(body, 'Static Accuracy(SA)는 실제 static GT 점 중 보존된 비율, Dynamic Accuracy(DA)는 실제 dynamic GT 점 중 제거된 비율이다. Average Accuracy(AA)는 SA와 DA의 기하평균, Harmonic Accuracy(HA)는 조화평균으로 계산하였다. SA와 DA는 백분율 단위로 계산하며, 조건별 평균은 네 데이터셋의 지표를 동일 가중으로 평균한 값이다.')
    paragraph(body, 'AA = √(SA × DA),     HA = 2 × SA × DA / (SA + DA)', 'Equation', 'center')
    paragraph(body, '아래의 Table 1~3은 기존 count 기반 실험을 정리하고, Table 4에서 가중 방식의 결과를 비교한다. 본 실험의 절대 수치는 공개 벤치마크의 최근접 거리 판정 결과와 동일한 프로토콜의 점수로 해석할 수 없다.', 'Note')

    paragraph(body, '4.2 상위 다섯 count 조건의 평균 성능', 'Heading2')
    paragraph(body, 'Table 1. Count 기반 조건별 네 데이터셋 평균 성능 상위 5개 (단위: %)', 'Caption')
    rows = []
    for x in top5:
        rows.append([x['순위'], x['검사 범위(m)'], x['count'], x['여윳값(m)'],
                     x['평균 SA(%)'], x['평균 DA(%)'], x['평균 AA(%)'], x['평균 HA(%)']])
    table(body, ['순위', 'R (m)', 'C', 'δ (m)', '평균 SA', '평균 DA', '평균 AA', '평균 HA'],
          rows, [650, 850, 650, 900, 1700, 1700, 1700, 1700], numeric_first=True)
    paragraph(body, 'R: 삭제 검사 반경, C: 삭제 임계 count, δ: 관측 깊이 여윳값.', 'Note')
    paragraph(body, 'R = 20 m, C = 2, δ = 0.20 m 조건이 평균 AA 84.98%, HA 84.84%로 이 다섯 조건 중 가장 높았다. 평균 SA는 82.96%, 평균 DA는 87.29%였으며, 가중 방식과 비교할 대표 count 설정으로 사용하였다.')

    paragraph(body, '4.3 데이터셋별 성능', 'Heading2')
    paragraph(body, 'Table 2. Table 1의 다섯 count 조건에 대한 데이터셋별 결과 (단위: %)', 'Caption')
    rows = [[x['전체 순위'], x['데이터셋'], x['SA(%)'], x['DA(%)'], x['AA(%)'], x['HA(%)']]
            for x in detail]
    table(body, ['조건', '데이터셋', 'SA', 'DA', 'AA', 'HA'],
          rows, [850, 2800, 1500, 1500, 1500, 1500], numeric_first=True)
    paragraph(body, '1번 조건은 KITTI 00에서 AA 89.29%, HA 89.18%, KITTI 05에서 AA 85.59%, HA 85.57%, AV2에서 AA 80.66%, HA 80.63%, Semindoor에서 AA 84.39%, HA 84.00%였다. 상위 다섯 조건 중 KITTI 05, AV2, Semindoor에서는 1번 조건의 AA와 HA가 가장 높았다.')
    paragraph(body, 'KITTI 00에서는 R = 15 m, C = 3, δ = 0.10 m인 4번 조건이 AA 90.67%, HA 90.64%로 더 높았다. 이 조건은 SA가 93.18%로 상승했으나 DA가 88.23%로 낮아졌다. 따라서 네 데이터셋 평균 기준의 대표 설정이 모든 데이터셋에서 개별 최적값을 내지는 않았다.')
    paragraph(body, 'Semindoor에서는 다섯 조건 모두 DA가 약 93%였으나 SA는 69.78~76.67%였다. 이 데이터셋에서는 dynamic 점 제거 성능을 유지하면서 static 점의 손실을 줄이는 것이 종합 지표 개선에 중요했다.')

    paragraph(body, '4.4 공개된 다른 방법과의 참고 비교', 'Heading2')
    paragraph(body, 'Table 3. 공개 벤치마크 방법 [5]과 count 기반 Dynamic D-Map 수치의 참고 비교 (단위: %; 판정 방식 상이)', 'Caption')
    external = original_methods()
    by_name = {('KITTI ' + row['데이터셋'][-2:] if row['데이터셋'].startswith('KITTI') else row['데이터셋']): row
               for row in detail if row['전체 순위'] == '1'}
    rows = []
    for dataset in ('KITTI 00', 'KITTI 05', 'AV2', 'Semindoor', '4개 평균'):
        for method, sa, da, aa, ha in external[dataset]:
            rows.append([dataset, method, f'{sa:.2f}', f'{da:.2f}', f'{aa:.2f}', f'{ha:.2f}'])
        source = old_mean if dataset == '4개 평균' else None
        if source is None:
            row = by_name[dataset]
            values = [row[f'{m}(%)'] for m in ('SA', 'DA', 'AA', 'HA')]
        else:
            values = [f'{source[m]:.2f}' for m in ('SA', 'DA', 'AA', 'HA')]
        rows.append([dataset, 'Dynamic D-Map (C=2)', *values])
    table(body, ['데이터셋', '방법', 'SA', 'DA', 'AA', 'HA'],
          rows, [1800, 3200, 1200, 1200, 1200, 1200])
    paragraph(body, 'Table 3의 다른 방법 수치는 공개 벤치마크 [5]에서 제시한 값이고, Dynamic D-Map 수치는 본 실험의 native voxel 점유 판정값이다. 두 결과는 같은 데이터셋 이름과 지표 공식을 사용하지만 보존·제거의 판정 방식이 다르므로, Table 3의 절대 점수나 방법 간 순위를 공정한 직접 비교로 해석하지 않는다. 동일 판정 규칙으로 모든 방법을 재평가하면 정량 순위를 비교할 수 있다.', 'Note')

    paragraph(body, '4.5 광선 통과율 가중 방식의 성능', 'Heading2')
    paragraph(body, 'Table 4. 대표 count 설정과 광선 통과율 가중 방식의 전체 GT 평가 (R = 20 m, δ = 0.20 m; 단위: %)', 'Caption')
    rows = []
    names = {'KITTI00': 'KITTI 00', 'KITTI05': 'KITTI 05',
             'AV2': 'AV2', 'Semindoor': 'Semindoor'}
    for item in report['per_dataset']:
        name = names[item['dataset']]
        for prefix, method in (('count2', 'Count, C=2'), ('weighted25', 'Weighted, T=2.5')):
            rows.append([name, method, *[f'{item[prefix + "_" + m]:.2f}'
                                          for m in ('SA', 'DA', 'AA', 'HA')]])
    for values, method in ((old_mean, 'Count, C=2'), (new_mean, 'Weighted, T=2.5')):
        rows.append(['4개 평균', method, *[f'{values[m]:.2f}' for m in ('SA', 'DA', 'AA', 'HA')]])
    table(body, ['데이터셋', '방법', 'SA', 'DA', 'AA', 'HA'],
          rows, [1800, 3200, 1200, 1200, 1200, 1200])
    paragraph(body, '광선 통과율 가중 방식은 평균 SA 86.50%, DA 84.86%, AA 85.51%, HA 85.34%를 기록하였다. Count 기반 대표 설정 대비 SA는 3.54%p 상승하고 DA는 2.43%p 하락했으며, AA와 HA는 각각 0.53%p, 0.50%p 상승했다. 네 데이터셋 모두 SA가 높아지고 DA가 낮아져, voxel을 삭제할 때 짧은 광선 통과를 약한 증거로 취급한 결과 static 구조 보존과 dynamic 점 제거 사이의 절충이 달라진 것으로 해석된다.')
    paragraph(body, 'KITTI 00에서는 AA가 2.10%p, HA가 2.21%p 개선되었고, AV2와 Semindoor에서도 두 종합 지표가 소폭 개선되었다. 반면 KITTI 05에서는 DA가 5.79%p 하락하여 AA가 0.95%p, HA가 1.22%p 낮아졌다. 따라서 T = 2.5의 네 데이터셋 평균 개선 폭은 작으며, 데이터셋별 효과는 균일하지 않다.')
    paragraph(body, 'Table 4의 두 방법은 같은 입력, GT, voxel 해상도, 전체 GT 판정 방식을 사용하였다. 가중 임계값 T = 2.5에 대한 네 데이터셋 비교이며, 다른 T의 네 데이터셋 성능이나 공개 벤치마크 방법에 대한 우열까지 뜻하지 않는다.', 'Note')

    section = sub(body, 'sectPr')
    sub(section, 'pgSz', {'w': 11906, 'h': 16838})
    sub(section, 'pgMar', {'top': 900, 'right': 850, 'bottom': 900,
                           'left': 850, 'header': 360, 'footer': 360, 'gutter': 0})
    return xml(root)


def package():
    doc = document_xml()
    rels = ET.Element('{' + P + '}Relationships')
    ET.SubElement(rels, '{' + P + '}Relationship', {
        'Id': 'rId1', 'Type': R + '/styles', 'Target': 'styles.xml'})
    root_rels = ET.Element('{' + P + '}Relationships')
    ET.SubElement(root_rels, '{' + P + '}Relationship', {
        'Id': 'rId1', 'Type': R + '/officeDocument', 'Target': 'word/document.xml'})
    ET.SubElement(root_rels, '{' + P + '}Relationship', {
        'Id': 'rId2', 'Type': 'http://schemas.openxmlformats.org/package/2006/relationships/metadata/core-properties',
        'Target': 'docProps/core.xml'})
    content = ET.Element('{' + C + '}Types')
    for extension, content_type in [('rels', 'application/vnd.openxmlformats-package.relationships+xml'),
                                    ('xml', 'application/xml')]:
        ET.SubElement(content, '{' + C + '}Default',
                      {'Extension': extension, 'ContentType': content_type})
    for part, content_type in [
        ('/word/document.xml', 'application/vnd.openxmlformats-officedocument.wordprocessingml.document.main+xml'),
        ('/word/styles.xml', 'application/vnd.openxmlformats-officedocument.wordprocessingml.styles+xml'),
        ('/docProps/core.xml', 'application/vnd.openxmlformats-package.core-properties+xml'),
    ]:
        ET.SubElement(content, '{' + C + '}Override',
                      {'PartName': part, 'ContentType': content_type})
    core = ET.Element('{' + CP + '}coreProperties')
    ET.SubElement(core, '{' + DC + '}title').text = 'Dynamic D-Map: 수정된 3.2절 및 4장'
    ET.SubElement(core, '{' + DC + '}description').text = 'Count 방식과 광선 통과율 가중 방식의 실험 문안'
    ET.SubElement(core, '{' + DCT + '}created', {'{' + XSI + '}type': 'dcterms:W3CDTF'}).text = '2026-12-02T00:00:00Z'
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    if OUTPUT.exists():
        raise FileExistsError('Refusing to replace existing Word file: ' + str(OUTPUT))
    with ZipFile(OUTPUT, 'x', ZIP_DEFLATED) as archive:
        archive.writestr('[Content_Types].xml', xml(content))
        archive.writestr('_rels/.rels', xml(root_rels))
        archive.writestr('word/document.xml', doc)
        archive.writestr('word/_rels/document.xml.rels', xml(rels))
        archive.writestr('word/styles.xml', styles_xml())
        archive.writestr('docProps/core.xml', xml(core))
    print(OUTPUT)


if __name__ == '__main__':
    package()
