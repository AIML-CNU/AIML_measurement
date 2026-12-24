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

이 파일들이 없으면 모터 코드와 모터 없이 하는 시험이 모두 ImportError 로 멈춥니다. 다른 파일은 고칠 필요가 없습니다.
