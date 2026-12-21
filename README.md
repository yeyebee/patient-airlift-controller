# 환자 에어리프트 컨트롤러

[![튜브와 호스, 두 버튼이 달린 에어리프트 컨트롤러의 전체 모습](docs/airlift-system.jpg)](https://youtu.be/LRgmn125AiI)

Arduino Nano가 서보 두 개로 공기 경로를 정한 뒤 기성 에어 펌프를 조작하는 시제품이다. **배기(D2)** 를 누르면 튜브에 공기를 넣고, **흡기(D3)** 를 누르면 튜브 안의 공기를 바깥으로 내보낸다. 가동 중에는 어느 버튼으로든 정지할 수 있다.

**[쇼케이스 영상 보기](https://youtu.be/LRgmn125AiI)** · [작동 영상](https://youtu.be/mHcM1L43Kh4) · [개발 영상](https://youtu.be/r1VZrZyIxqM)

| 컨트롤러 내부 | 공기 경로를 바꾸는 서보와 기어 |
|---|---|
| ![펌프 기판과 Nano를 연결한 모습](docs/controller-inside.jpg) | ![작업대에서 시험한 서보와 기어](docs/servo-gears.jpg) |

## 제작과 동작

- [제작기](docs/blog-post.md)에서 결선과 버튼·서보·펌프의 동작 순서를 읽을 수 있다.
- [결선·동작 카드](docs/card.html)는 파일을 내려받아 브라우저로 열면 작동한다. 핀을 선택하거나 두 버튼으로 시퀀스를 시험할 수 있다.
- [현재 펌웨어](main_v3/main_v3.ino)는 Arduino Nano(ATmega328P)용이다. Arduino AVR Boards, Servo, DFRobotDFPlayerMini 라이브러리를 사용한다. SoftwareSerial은 AVR 코어에 포함된다.
- [음성 파일 두 개](mp3/)는 microSD의 `/mp3/` 폴더에 같은 이름으로 복사한다. 시리얼 모니터 속도는 115200 baud다.

이전 버전은 [첫 서보 스케치](main.ino)와 [두 번째 스케치](main_v2/main_v2.ino)에 보관했다. 결선 카드와 제작기는 `main_v3` 기준이다.
