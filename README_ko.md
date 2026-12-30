# BIM-DES-Robot 시제품 (철골 본볼팅)

IFC를 읽어 볼트 단위 작업을 뽑고, 로봇이 닿는 위치를 계산한 뒤, 인력·로봇 협업 DES 모델을 자동 생성해 비교합니다.

## 실행 (Windows, GPU 불필요, Python 3.10 이상)
    pip install ifcopenshell simpy numpy pandas matplotlib
    python demo.py          # 1분 이내 확인
    python experiments.py   # 전체 실험 (2코어 기준 약 13분)
    python extra.py         # 로봇 100% 대 최적 배분
    python plot.py          # 그림
    python drill.py         # 두 번째 공종: 천장 천공 (약 1분)
    python common_rule.py   # 두 공종 공통 간이식 검증, 현장별 재배치 시간 역산
    python plot_two_trades.py
    # 실제 건물 (pip install shapely trimesh rtree, git clone https://github.com/RWTH-E3D/DigitalHub)
    python real_bim.py <DigitalHub/Version_2 폴더>
    python real_bundle.py <같은 폴더>
    python real_plot.py <같은 폴더>
    python gen_verify.py    # 생성기 검증 (약 1분)
    python video_check.py   # 영상 측정값 적용 (약 10초)
    python second_building.py <Clinic_*.ifc 폴더> <같은 폴더>   # 두 번째 건물과 표준 최대 간격 조건 (약 7분)
    python gen_real.py <같은 폴더>   # 재생성과 활동 단위 비교 (약 1분)

## 구성
| 파일 | 역할 |
|---|---|
| make_ifc.py | 논문에 실린 현장 1개 절을 IFC4로 재구성 |
| ifc_reader.py | IFC 관계(IfcRelConnectsWithRealizingElements)에서 볼트 작업 추출 |
| feasibility.py | 도달거리·접근 방향·데크 차폐·기둥 간섭으로 거치 위치 산출 |
| des.py | 수작업으로 코딩한 SimPy 모델(검증 기준) (인력 시간·로봇 성능 상수 포함) |
| drill.py | 천장 천공의 IFC 생성, 작업영역 규칙, 작업시간. 판독기와 DES는 재사용 |
| generator.py | **BIM→DES 모델 생성기.** 작업점·로봇 위치·배분안에서 활동·선후행·자원을 만들고, 구조 검사 후 범용 해석기로 실행. 배분 탐색 실험은 모두 이 경로를 사용하며, 전담 운용 계산 일부는 결과가 같은 des.py를 직접 호출 |
| gen_verify.py | 생성 모델과 수작업 코딩 모델(des.py) 비교 220개 모델·4,400회, 오류 주입 시험 |
| gen_real.py | 실제 건물의 설계 변경 재생성, 부재 기반 방식과의 비교 |
| video_check.py | 공개 영상 2편에서 잰 재배치 시간(data/video_measurements.csv) 적용, nLink 영상 재현 시험 |
| second_building.py | 의료·치과 클리닉 1층에 같은 방법 적용, DW/144 최대 간격 조건을 두 건물에 적용 |
| common_rule.py | 간이식과 DES 비교 |
| data/inputs.csv | 모든 입력값의 출처와 실측·가정 구분 (기록용이며 코드가 읽지는 않음) |
| out/*.csv | 실험 결과, validation.json은 검증값 |

실제 BIM을 쓰려면 볼트군마다 BimDes_BoltGroup 속성(Face, JointKind, Rows, Cols, RowPitch, ColPitch)과 접합 관계가 필요합니다. 일반 Revit 내보내기에는 대개 없으므로 변환기가 추가로 필요합니다.

## 알려진 한계
1. 스팬, 층고, 단면, 작은보 배치, 볼트 면별 분배는 가정입니다.
2. 재배치 시간은 문헌 값이 없어 변수로 두었습니다. 공개 영상 2편에서 잰 값은 3건뿐이고 한 사람이 한 번 판독했습니다. 결과는 이 값에 가장 민감합니다.
3. JFE 실측은 교량의 1차 조임 61본입니다. 건축 철골 본조임에 그대로 옮긴 것은 가정입니다.
4. 임태경 외(2011) 표3의 요소작업 시간을 합하면 본볼팅은 1,046분이지만 같은 논문 표4는 1,370분(기둥 136, 거더 929, 작은보 306)입니다. 표4를 기준으로 쓰고 표3 분포의 모양은 유지했습니다. 차이의 이유는 논문에서 찾지 못했습니다. 환경변수 STEEL_TIMES=table3으로 표3 값을 쓸 수 있고, 그 결과는 out/E6_table3_times.csv에 있습니다.
5. 형상 판정은 관절 역기구학이나 부재 충돌을 풀지 않은 근사입니다. 작업자와 로봇의 안전 이격도 반영하지 않았습니다.
6. 배분은 휴리스틱 탐색이며 최적해를 보장하지 않습니다.
7. 천공의 구멍 배치는 가상입니다. 배치에 따라 역산한 재배치 시간이 4.2~8.2분으로 달라집니다.
8. 한 현장(309홀/일)으로 보정한 모델은 다른 현장(500홀/일 보고)을 205~224홀/일로 예측해 절반 이상 빗나갑니다. 절대값 예측 도구로 쓰지 마십시오.

## 실제 건물 적용 (real/)
모델: RWTH Aachen University E3D, DigitalHub V2, MIT 라이선스. 원본 IFC는 묶음에 넣지 않았습니다.
9. 모델에 지지물이 없어 앵커를 도출했습니다. 구리관은 DIN EN 806-4 표 간격(스테인리스에도 준용), HT 배수관은 10×외경, 사각 덕트는 2.0 m 간격 양측 2점입니다. 사각 덕트 2.0 m는 DW/144(2013) 표 16의 최대값(1.0 m 이하 3.0 m, 초과 2.5 m)보다 촘촘한 가정입니다. HT 값은 제조사(Ostendorf) 표와 비슷합니다.
10. 0.5 m 미만 경로 371개와 이음쇠·기기 지지는 제외했습니다. 전기·소방 설비는 모델에 없습니다.
11. 매단 천장 행거 격자 0.9 x 1.0 m, 로봇 이격 0.45 m는 가정입니다.
12. 층간 이동, 토털스테이션 시야, 자재 적치는 반영하지 않았습니다.

## 생성된 모델
real/generated_model.json: DigitalHub 기본 모델(활동 730개, 선후행 729개). 각 활동은 작업점 번호를, 작업점은 IFC GlobalId를 가집니다.
결과 표: out/G1_equivalence.csv, real/G2_regeneration.csv, real/G3_activity_unit.csv

## 두 번째 건물
buildingSMART Medical-Dental Test Files(2020), CC BY 4.0, https://github.com/buildingsmart-community/Community-Sample-Test-Files . 원본은 넣지 않았고, real/clinic_*.ifc와 clinic_anchors.csv는 설비 모델에서 지지 앵커를 새로 도출한 파생물입니다. 2층 합성 데크 하부만 다루며, 보 아래 점은 제외했습니다.
결과: real/B0_info.json, B1_second_building.csv, B2_activity_unit.csv
