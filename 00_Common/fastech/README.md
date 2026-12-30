# FASTECH 라이브러리 자리

이 폴더에는 FASTECH Ezi-MOTION Plus-E 의 파이썬 래퍼와 DLL 이 들어가야 합니다.
FASTECH 배포물이라 저장소에는 넣지 않았습니다. FASTECH 가 제공하는 파이썬 예제의 `Include_Python_x64` (64-bit) 에서
아래 파일을 이 폴더에 복사하세요.

- `EziMOTIONPlusE.dll`
- `FAS_EziMOTIONPlusE.py`
- `FAS_EziMOTIONPlusE_Internal.py`
- `MOTION_DEFINE.py`
- `MOTION_EziSERVO2_DEFINE.py`
- `ReturnCodes_Define.py`

이 파일들이 없으면 모터 코드는 ImportError 로 멈춥니다. 다른 파일은 고칠 필요가 없습니다.
모터 없이 하는 시험은 `00_Common/tests/fake_fastech.py` 의 대체 모듈로 돕니다.

FASTECH 예제는 `examples` 폴더에 둡니다 (없어도 코드는 돕니다). 참고용이라 코드에서 쓰지 않고, 저장소에도 올리지 않습니다.
모터를 움직이거나 드라이브 파라미터를 쓰는 예제가 있으니 그대로 실행하지 마세요.
