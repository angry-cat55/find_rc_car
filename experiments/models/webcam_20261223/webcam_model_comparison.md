# 외부 웹캠 기반 객체 검출 모델 6종 비교 분석

**ROKEY 10기 B-2 미니 프로젝트 | 2026-12-23 | Baseline 실험**

## 1. 실험 목적 및 결론

외부 고정 웹캠에서 `rc_car`와 `dummy`를 검출하는 모델 6종을 비교한다. RC카 추종에 필요한 검출 지속성, 오인식 방지, 위치 정확도 및 추론 지연을 중심으로 평가한다.

**우선 선정: YOLOv8n.** Validation mAP50 99.94%, Recall 100%, Test RC카 Recall 96.30%, 정탐률 96.15%, 추론 지연 11.03 ms를 기록했다. YOLO11n은 mAP50-95 92.47%로 위치 검출 성능 비교 후보이며, RT-DETR-L은 동일한 Test RC카 Recall을 보였으나 지연이 약 3.93배 높았다.

## 2. 실험 조건과 데이터 출처

| 항목 | 내용 |
|---|---|
| 입력 | 외부 웹캠 촬영 이미지 |
| 클래스 | 0: dummy, 1: rc_car |
| 모델 | YOLOv8n, YOLOv8s, YOLO11n, RT-DETR-L, Faster R-CNN 320, SSDLite 320 |
| 최대 Epoch | 100 (실행 설정 기준) |
| 평가 환경 | Colab GPU 학습 및 평가 (T4 사용 계획; 최종 GPU 로그 미제공) |
| 데이터 분할 | 공통 Train / Validation / Test 사용 계획 |
| 출처 | 사용자 제공 Colab 최종 결과 스크린샷 및 RT-DETR 21 Epoch 로그 |
| Validation 규모 | RT-DETR 로그 기준 68 이미지, 99 객체 |
| 입력 크기 | YOLO/RT-DETR 640 설정, 나머지 320 모델 명칭 기준; 실제 모델별 설정 파일 확인 필요 |

실험 결과는 웹캠 데이터에 한정한다. 정확한 Batch, optimizer, augmentation, split별 개수 및 GPU는 원본 설정 파일 미제공으로 확정하지 않는다. 모델별 입력 크기와 구현 차이가 있어 순수 아키텍처만의 통제 비교가 아니라 실제 설정별 후보 비교이다.

## 3. Training 결과

| 모델 | 종료 Epoch | 학습 시간 (min) | 평균 초/Epoch |
| --- | --- | --- | --- |
| YOLOv8n | 71 | 14.0838 | 11.90 |
| YOLOv8s | 38 | 7.6834 | 12.13 |
| YOLO11n | 70 | 14.1691 | 12.14 |
| RT-DETR-L | 45 | 48.3802 | 64.51 |
| Faster R-CNN | 60 | 19.4775 | 19.48 |
| SSDLite | 85 | 20.7991 | 14.68 |
총 학습 시간: **124.59분** (모델별 기록 합계, 검증·다운로드 등 별도 소요 시간 제외). YOLOv8s가 가장 짧고 RT-DETR-L이 가장 길다. 종료 Epoch는 수렴 및 조기 종료 조건의 영향을 받으므로 단독 성능 지표가 아니다.

![종료 Epoch 비교](graphs/01_epochs.png)

*종료 Epoch 비교*


![총 학습 시간 비교](graphs/02_training.png)

*총 학습 시간 비교*


![Epoch당 평균 시간 비교](graphs/03_epoch_time.png)

*Epoch당 평균 시간 비교*

## 4. Validation 결과

| 모델 | mAP50 (%) | mAP50-95 (%) | Precision (%) | Recall (%) | Max F1 (%) | F1 Confidence |
| --- | --- | --- | --- | --- | --- | --- |
| YOLOv8n | 99.94 | 91.42 | 98.15 | 100.00 | 99.06 | 0.720 |
| YOLOv8s | 99.91 | 90.14 | 100.00 | 98.08 | 99.02 | 0.825 |
| YOLO11n | 99.83 | 92.47 | 100.00 | 98.08 | 99.02 | 0.750 |
| RT-DETR-L | 99.88 | 91.75 | 99.04 | 99.04 | 99.04 | 0.810 |
| Faster R-CNN | 95.03 | 63.62 | 96.90 | 95.09 | 95.95 | 0.655 |
| SSDLite | 91.87 | 52.27 | 92.09 | 84.41 | 87.97 | 0.285 |

- mAP50: IoU 0.5 기준 AP의 클래스 평균. YOLO 계열과 RT-DETR은 모두 99% 이상이다.
- mAP50-95: IoU 0.50~0.95의 여러 기준에서 평균 AP를 산출한다. YOLO11n이 92.47%로 가장 높으며 YOLOv8n과 1.05%p 차이다. 실제 좌표 오차를 직접 측정한 값은 아니다.
- Precision: TP/(TP+FP), Recall: TP/(TP+FN). YOLOv8n은 Recall 100%, YOLOv8s와 YOLO11n은 Precision 100%를 기록했다. 이는 해당 검증 평가 조건에서의 결과이다.
- Max F1 및 F1 Confidence: 검증 Confidence 탐색에서 얻은 최대 F1과 대응 임계값. 모델마다 최적 임계값이 다르며, 표의 Precision/Recall과 Max F1이 반드시 같은 집계 방식인지는 원본 코드 확인이 필요하다.
- SSDLite는 최적 Confidence가 0.285로 가장 낮다. 모델 간 Confidence는 보정 특성이 달라 직접 확률처럼 비교할 수 없다.

![mAP50 및 mAP50-95 비교](graphs/04_map.png)

*mAP50 및 mAP50-95 비교*


![Precision / Recall / Max F1 비교](graphs/05_prf.png)

*Precision / Recall / Max F1 비교*


![Validation 최적 Confidence 비교](graphs/06_threshold.png)

*Validation 최적 Confidence 비교*

## 5. Test 결과

| 모델 | 정탐률 (%) | 지연 (ms) | FPS | 평균 Confidence (%) | RC카 Recall (%) | Dummy→RC (건) |
| --- | --- | --- | --- | --- | --- | --- |
| YOLOv8n | 96.1538 | 11.0271 | 90.6854 | 90.87 | 96.30 | 0 |
| YOLOv8s | 94.1176 | 12.6741 | 78.9009 | 89.87 | 88.89 | 0 |
| YOLO11n | 96.0784 | 12.7831 | 78.2285 | 89.06 | 92.59 | 0 |
| RT-DETR-L | 94.3396 | 43.3285 | 23.0795 | 90.48 | 96.30 | 0 |
| Faster R-CNN | 85.7143 | 19.9727 | 50.0682 | 95.33 | 88.89 | 0 |
| SSDLite | 70.9091 | 30.5261 | 32.7588 | 73.27 | 59.26 | 0 |

정탐률은 기존 실험 정의인 TP/(TP+FP+FN)×100이며 일반 분류 Accuracy와 다르다. 추론 FPS는 지연의 역수에 해당하는 처리량 지표로 실제 웹캠 스트림 FPS를 의미하지 않는다. 정확한 타이밍 범위는 원본 코드 확인이 필요하다.

### 5.1 정탐률과 RC카 Recall

YOLOv8n이 정탐률 96.1538%로 1위이며 YOLO11n과 차이는 0.0754%p에 불과하다. RC카 Recall은 YOLOv8n과 RT-DETR-L이 공동 1위이다. SSDLite의 RC카 Recall은 59.26%로 지속 추종 목적에 불리하다.

![Test 정탐률 비교](graphs/07_correct.png)

*Test 정탐률 비교*


![Test RC카 Recall 비교](graphs/11_rc_recall.png)

*Test RC카 Recall 비교*


### 5.2 추론 지연 및 처리량

YOLOv8n은 11.0271 ms로 가장 빠르며 YOLO11n보다 약 13.7% 낮은 지연을 보인다. RT-DETR-L은 43.3285 ms로 약 3.93배의 지연이 발생한다. SSDLite가 경량 모델임에도 이번 환경에서 YOLOv8n보다 느렸으며, 원인은 연산자·프레임워크·전후처리 차이 등을 별도로 프로파일링해야 확정할 수 있다.

![Test 추론 지연 비교](graphs/08_latency.png)

*Test 추론 지연 비교*


![Test 추론 처리량 비교](graphs/09_fps.png)

*Test 추론 처리량 비교*


### 5.3 평균 Confidence와 오인식

Faster R-CNN의 평균 Confidence는 95.33%로 가장 높지만 정탐률은 85.71%이다. 높은 Confidence가 높은 검출률을 보장하지 않는다. 모든 모델에서 Dummy→RC카 오인식은 0건이다. 단, 배경 오탐이나 중복 검출까지 0건이라는 뜻은 아니다.

![평균 Confidence 비교](graphs/10_confidence.png)

*평균 Confidence 비교*


![Dummy→RC카 오인식 비교](graphs/12_dummy.png)

*Dummy→RC카 오인식 비교*

## 6. 모델 선정 및 Trade-off

| 모델 | 강점 | 한계 | 우선순위 (제안) |
|---|---|---|---|
| YOLOv8n | 최고 Test 정탐률·속도, 공동 최고 RC카 Recall | mAP50-95 3위 | 1 |
| YOLO11n | 최고 mAP50-95, 높은 Precision | RC카 Recall 92.59% | 2 |
| RT-DETR-L | 높은 mAP50-95, 공동 최고 RC카 Recall | 높은 지연·학습 비용 | 3 |
| YOLOv8s | 짧은 학습 시간, 높은 Precision | v8n 대비 Recall·지연 열세 | 4 |
| Faster R-CNN | 높은 평균 Confidence | 상대적으로 낮은 위치 정확도·정탐률 | 5 |
| SSDLite | 경량 아키텍처 | 낮은 RC카 Recall, 이번 환경에서 속도 이점 없음 | 6 |

선정 우선순위는 RC카 Recall과 오인식 방지, 지연을 우선하고 mAP50-95를 함께 고려한 정성적 판단이다. 별도의 가중치 점수를 임의로 만들지 않았다.

![RC카 Recall과 추론 지연의 Trade-off (좌상단이 유리)](graphs/13_tradeoff.png)

*RC카 Recall과 추론 지연의 Trade-off (좌상단이 유리)*

| 핵심 비교 | YOLOv8n | YOLO11n | RT-DETR-L |
|---|---:|---:|---:|
| Validation mAP50-95 | 91.42% | **92.47%** | 91.75% |
| Test RC카 Recall | **96.30%** | 92.59% | **96.30%** |
| Test 정탐률 | **96.1538%** | 96.0784% | 94.3396% |
| Test 지연 | **11.0271 ms** | 12.7831 ms | 43.3285 ms |
| Dummy→RC | 0 | 0 | 0 |

## 7. 해석의 한계 및 추가 검증

| 한계 | 영향 | 확인 방법 |
|---|---|---|
| 연속 촬영 유사 프레임 | 데이터 누수 가능성 | 촬영 세션 단위 분할 및 독립 촬영 테스트 |
| Test 표본 수 미확인 | 작은 성능 차이의 통계적 신뢰도 불명 | 클래스별 객체 수 및 TP/FP/FN 확인 |
| Epoch별 원본 기록 미제공 | 과적합·수렴 과정 판단 불가 | results.csv 및 Loss/mAP 곡선 확인 |
| Confusion Matrix 원본 미제공 | 배경 오탐·미검출 유형 분석 제한 | raw/normalized matrix 및 실패 이미지 확인 |
| 모델별 설정 차이 | 순수 아키텍처 효과 분리 불가 | 입력 크기, Batch, optimizer 등 설정 기록 |
| 단일 실행 결과 | Seed별 변동성 불명 | 반복 학습 및 평균·표준편차 보고 |
| Test 결과 이미 열람 | 추가 튜닝 시 평가 편향 가능 | Validation으로 튜닝하고 새 독립 Test 사용 |

현재 그래프는 최종 집계 수치로 재작성한 비교 그래프이며, 실제 Epoch별 Loss 또는 Confidence 곡선을 재현한 것이 아니다. 과적합 여부는 이 자료만으로 확정할 수 없다.

## 8. 최종 결론

외부 웹캠 기반 6종 Baseline 비교에서 YOLOv8n은 가장 낮은 추론 지연과 가장 높은 Test 정탐률, 공동 최고 RC카 Recall을 확보하였다. YOLO11n은 엄격한 IoU 기준에서 가장 높은 mAP를 보였으나 현재 추종 목적에서는 YOLOv8n의 검출 지속성과 속도 균형이 더 유리하다. 따라서 YOLOv8n을 웹캠 적용 우선 후보로 선정하고 YOLO11n을 비교 후보로 유지한다. 단, 작은 표본과 데이터 분할의 한계를 고려하여 독립 웹캠 촬영 데이터에서 최종 성능을 재검증해야 한다.

## 부록. 원본 결과

![Colab 결과 스크린샷](graphs/source.png)

수치 원본: `metrics.csv`. 모든 비교 그래프는 해당 표의 수치로 생성하였다.
