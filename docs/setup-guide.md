# 새 컴퓨터에서 환경 구축하기 (KSP + kRPC + KSP AI Bridge + Claude Code)

다른 컴퓨터에서 이 프로젝트를 처음부터 다시 세팅할 때 따라 하는 매뉴얼입니다.

표기:
- **[확인]** 이 프로젝트를 진행하며 직접 해 보고 결과를 확인한 내용
- **[문서]** 공식 문서·배포 페이지에서 확인했지만 이 프로젝트에서 직접 해 보지는 않은 내용
- **[미확인]** 아직 확인하지 못했거나 직접 채워 넣어야 하는 내용

> 경로 표기: `<KSP 폴더>`는 KSP가 설치된 폴더입니다. 컴퓨터마다 다릅니다.
> 예) `C:\Program Files (x86)\Steam\steamapps\common\Kerbal Space Program`,
> `D:\SteamLibrary\steamapps\common\Kerbal Space Program`

## 0. 전체 구조

```
[Claude (채팅 / Claude Code)] --MCP--> [KSP AI Bridge 플러그인] ----+
                                                                  |--> [Kerbal Space Program 1.12.5]
[내 파이썬 스크립트 (scripts/)] --kRPC--> [kRPC 서버 모드] ---------+
```

- **KSP AI Bridge**: Claude가 MCP로 KSP를 직접 조작하게 해 주는 모드. (지휘관 역할 실험용)
- **kRPC**: 파이썬 스크립트가 KSP의 데이터를 읽고 조종하게 해 주는 모드. (직접 만든 제어 코드용)
- 두 모드가 동시에 설치돼 있어도 되는지는 이 프로젝트에서 **[확인]** 상태로, kRPC를 설치한 뒤 kRPC 스크립트 비행에 성공했습니다.
  다만 두 쪽에서 동시에 조종하면 충돌하므로 한 번에 한쪽만 쓰세요.

## 1. 준비물

| 항목 | 내용 |
|---|---|
| KSP | Kerbal Space Program **1.12.5** (이 프로젝트는 Steam 판) |
| OS | Windows 10/11 (이 프로젝트에서 사용) |
| Python | 3 계열. 이 프로젝트에서는 **[확인]** Python 3.14로 `pip install krpc`가 성공 |
| CKAN | KSP 모드 관리 프로그램 |
| Claude | Claude 계정(Claude Code는 Pro 이상 등 유료 계정이 필요 — **[문서]**) |

## 2. KSP 기본 확인

1. Steam에서 KSP를 설치하고 한 번 실행해서 메인 화면까지 확인한 뒤 종료합니다.
2. Steam 라이브러리에서 KSP 우클릭 → 관리 → 로컬 파일 보기로 `<KSP 폴더>`를 엽니다.
3. `<KSP 폴더>\GameData` 폴더가 있는지 확인합니다.

## 3. CKAN 설치와 KSP 인스턴스 지정

1. [CKAN](https://github.com/KSP-CKAN/CKAN/releases)에서 Windows용 설치 파일(또는 `ckan.exe`)을 받습니다. **[문서]**
2. 처음 실행하면 KSP 설치 폴더(인스턴스)를 고르라고 합니다. `<KSP 폴더>`를 지정합니다.
3. 이 프로젝트에서는 `<KSP 폴더>` 안에 `ckan-windows.exe`를 두고 쓰는 "portable" 인스턴스였고,
   창 제목에 `KSP 1.12.5.3190`이 표시됐습니다. **[확인]**
4. CKAN 화면 이름(한글판): `모드 관리`, `새로고침`, `가능한 업데이트들을 추가`, `변경 적용하기`, `필터`, 위쪽 `검색`창. **[확인]**

## 4. kRPC 서버 설치 (CKAN)

1. CKAN 검색창에 `krpc`를 입력합니다.
2. 목록에 여러 항목이 나옵니다. **고르는 것은 `kRPC: Remote Procedure Call Server`** 입니다. **[확인]**
   - 이 프로젝트에서 설치한 버전: **v0.8.0** (최대 호환 버전 1.12.5)
   - `KRPC MechJeb`: MechJeb2용 연동이라 필요 없음
   - `KRPC.Bridge`: 제작자가 다른 별개 모드로, kRPC 서버 본체가 아님(정확한 용도는 확인 못 함)
3. 왼쪽 체크박스를 켜고 `변경 적용하기`를 눌러 설치합니다. 의존 모드를 같이 설치하겠냐고 물으면 승인합니다.
4. 설치 후 CKAN을 닫습니다.
5. 호환되지 않는다고 표시되면 CKAN 설정에서 호환 가능한 게임 버전에 1.12 계열이 허용돼 있는지 확인합니다. **[문서]**

CKAN을 쓰지 않는 수동 설치도 가능합니다. **[문서]** kRPC 공식 문서(`https://krpc.github.io/krpc/getting-started.html`)를 참고하세요.

## 5. kRPC 서버 켜기

1. KSP를 실행하고 세이브를 불러옵니다.
2. 화면에 kRPC 서버 창이 뜹니다.
3. `Start server`를 누릅니다. 신호등이 초록색이 되면 서버가 켜진 것입니다. **[문서]**
4. 고급 설정에서 `Auto-start server`를 켜 두면 게임이 로드될 때 서버가 자동으로 켜집니다. **[문서]**

## 6. 파이썬 클라이언트 설치와 연결 확인

1. 시작 → `cmd` → 명령 프롬프트를 엽니다.
2. 설치:

   ```
   pip install krpc
   ```

   이 프로젝트의 결과: `krpc-0.8.0`, `protobuf-7.37.0` 설치 성공. **[확인]**
3. **서버와 클라이언트의 버전을 맞추세요.** 서버가 0.8.0이면 클라이언트도 0.8.0입니다.
4. 연결 확인 (KSP에서 세이브를 불러오고 서버를 켠 상태):

   ```
   python -c "import krpc; c=krpc.connect(); print(c.krpc.get_status().version)"
   ```

   `0.8.0`이 출력되면 성공입니다. **[확인]**

### kRPC 0.8.0 API 주의

- 오래된 예제의 `autopilot.engage()` / `autopilot.disengage()`는 없습니다.
  `autopilot.engaged = True` / `False`를 씁니다. **[확인]** (`AttributeError`로 확인)
- 그 외에도 바뀐 부분이 있을 수 있으니, 클래스에 어떤 항목이 있는지 직접 볼 수 있습니다:

  ```
  python -c "import krpc; c=krpc.connect(); print([x for x in dir(c.space_center.AutoPilot) if not x.startswith('_')])"
  ```

## 7. KSP AI Bridge 설치

배포 정보: SpaceDock `https://spacedock.info/mod/4679/KSP%20AI%20Bridge`, GitHub `IshiakiZ/ksp-ai-bridge`
(이 프로젝트에서 사용한 버전: 0.11.0, KSP 1.12.5용, 2026-11-22 배포, 라이선스 CC-BY-4.0) **[문서]**

1. 위 페이지에서 최신 zip을 받아 압축을 풉니다.
2. 0.7.0 릴리스 노트에는 이렇게 적혀 있었습니다. **[문서]**
   압축 푼 폴더에서 `python3 install.py`(Windows는 `python install.py`일 수 있음)를 실행하면 게임을 찾아
   GameData에 플러그인을 복사하고 Claude에게 알려 준다고 합니다. 최신 버전의 절차는 GitHub 위키에서 확인하세요.
3. 이 프로젝트의 실제 설치 결과 **[확인]**:
   - 플러그인이 `<KSP 폴더>\GameData\AIBridge`에 설치됨
   - Claude 데스크톱 앱의 설정 파일 `claude_desktop_config.json`에 `ksp`라는 MCP 서버가 등록됨
     (파이썬 3.11, `KSP_DIR` 환경변수에 `<KSP 폴더>` 지정)
   - 게임 안에 AI Bridge 패널이 나타나고 `port 5770`이 표시됨
4. 시험은 별도 샌드박스 세이브(`ai_bridge_test`)에서 하는 것을 권합니다.

### 이 컴퓨터에서 어떻게 설치했는지 (직접 채워 넣기) **[미확인]**

- AI Bridge 설치를 `install.py`로 했는지, 수동 복사로 했는지:
- `claude_desktop_config.json` 위치와 실제 내용(경로 부분만, 비밀값 제외):
- Claude Code에서 같은 MCP 서버를 쓰는 방법(`claude mcp ...` 설정 여부):

## 8. Claude Code 설치 (Windows)

공식 문서 기준입니다. **[문서]**

- 요구 사항: Windows 10 1809 이상, RAM 4GB 이상, 인터넷 연결. 관리자 권한은 필요 없습니다.
- PowerShell(프롬프트가 `PS C:\...>`로 보이는 창)에서:

  ```
  irm https://claude.ai/install.ps1 | iex
  ```

- CMD(프롬프트가 `C:\...>`)에서:

  ```
  curl -fsSL https://claude.ai/install.cmd -o install.cmd && install.cmd && del install.cmd
  ```

- 설치 중에는 진행 표시가 안 나옵니다. 끝나면 **새 터미널**을 열고 확인합니다:

  ```
  claude --version
  ```

  버전 번호가 나오면 성공입니다. "찾을 수 없다"는 오류면 PATH 문제로, 공식 문제 해결 문서를 보세요.
- 점검: `claude doctor`
- 처음 실행: 프로젝트 폴더에서 `claude`를 실행하고 브라우저 안내에 따라 로그인합니다.
- Git for Windows는 선택 사항입니다. 설치돼 있으면 Git Bash를 쓰고, 없으면 PowerShell 도구로 동작합니다.
- 오류가 `The token '&&' is not a valid statement separator`이면 PowerShell인데 CMD용 명령을 넣은 것입니다.
  `'irm' is not recognized`이면 CMD인데 PowerShell용 명령을 넣은 것입니다.
- 터미널 없이 쓰려면 Claude 데스크톱 앱의 Code 기능을 쓸 수도 있습니다.
- 윈도에서 WinGet을 쓰는 방법도 있습니다: `winget install Anthropic.ClaudeCode` (자동 업데이트 안 됨)

## 9. 이 저장소 스크립트 실행

```
git clone https://github.com/jaehun0117/ksp-physical-ai
cd ksp-physical-ai
python scripts/ksp_ascent_pid.py --apoapsis 80000 --heading 90
```

- 발사대에 로켓을 올리고 kRPC 서버를 켠 뒤 실행합니다.
- 스크립트가 끝날 때까지 비행 화면을 떠나지 마세요. 직접 SAS/WASD도 건드리지 마세요.
- 로그는 실행한 폴더에 `ascent_log.csv`로 저장됩니다.

## 10. 문제 해결 (이 프로젝트에서 실제로 만난 것)

| 증상 | 원인 | 해결 |
|---|---|---|
| `'AutoPilot' object has no attribute 'engage'` | kRPC 0.8.0에서 API가 바뀜 | `autopilot.engaged = True` 사용 |
| `ObjectNotLoadedException ... game is between states` | 스크립트 실행 중 KSP가 비행 화면을 벗어남 | 스크립트가 끝날 때까지 비행 화면 유지 |
| `ascent_log.csv`가 비어 있음 | 로그를 디스크에 바로 쓰지 않던 구버전 | v2 이후 줄마다 `flush` |
| 원궤도가 이상하게 높거나 근지점이 낮음 | 연소 중 진행 방향 고정, 연소 시간 추정 오류 | v3.1 사용 ([docs/progress.md](progress.md)) |
| BDArmory 가드 모드를 켜자 엔진이 멋대로 최대 추력 | 전투 모드가 엔진을 제어 | 비행 시험 때는 가드 모드를 끌 것 |
| 명령 프롬프트에서 `pip`을 찾을 수 없음 | 파이썬 미설치 또는 PATH 문제 | 파이썬 설치 시 PATH 추가 옵션 확인 **[미확인]** |

## 11. 다른 컴퓨터로 옮길 때 체크리스트

- [ ] KSP 1.12.5 설치 및 한 번 실행
- [ ] CKAN 설치, KSP 인스턴스 지정
- [ ] CKAN에서 `kRPC: Remote Procedure Call Server` 설치 → 서버 `Start server`
- [ ] 파이썬 설치, `pip install krpc` (서버와 같은 버전)
- [ ] 연결 확인 명령에서 버전 출력
- [ ] (선택) KSP AI Bridge 설치와 Claude 쪽 MCP 등록
- [ ] (선택) Claude Code 설치, `claude --version` 확인, 로그인
- [ ] 이 저장소 clone 후 `scripts/ksp_ascent_pid.py` 시험 비행

## 12. 참고 링크

- kRPC 시작하기: https://krpc.github.io/krpc/getting-started.html
- kRPC 릴리스: https://github.com/krpc/krpc/releases
- KSP AI Bridge(SpaceDock): https://spacedock.info/mod/4679/KSP%20AI%20Bridge
- KSP AI Bridge(GitHub): https://github.com/IshiakiZ/ksp-ai-bridge
- Claude Code 설치: https://code.claude.com/docs/en/setup
