# 얼음 넣기 부르는 법 (./omx cube pick --piles, 2026-12-26 약속. 바뀌면 이 파일을 고친다)

한 잔: `./omx cube pick --piles 3 --take 2 --json --set <세트>`     (처음, 모두 2단으로 새로 쌓은 더미 3개)
다음 잔: `./omx cube pick --piles rest --take 2 --json --set <세트>`  (바로 앞 실행이 남긴 더미에서 이어서)

- `--piles 1|2|3` 더미 수. 모두 `--high`단(1 또는 2, 기본 2)이라고 본다. 사람이 새로 쌓았을 때만 쓴다.
- `--piles rest` 앞 실행의 기록(더미마다 자리와 남은 단수)에서 이어 간다. 사진에 보이는 더미의 수와 자리가 기록과 다르면 움직이지 않고 거부한다.
  앞 실행이 중간에 실패했으면(`resumable` false) rest 는 거부된다. 사람이 정리하고 `--piles P` 로 새로 시작한다. 1단 더미가 섞이면 새로 시작할 수 없으니 모두 같은 단으로 쌓는다.
- `--take N` N개만 넣고 대기 자세로 끝낸다. 기본은 전부. 남은 것보다 크면 움직이지 않고 거부한다.
- `--dry-run` 검사만. 결과 파일과 더미 기록을 쓰지 않는다. `--json` 은 된다(`placed` 0).
- 재시도하지 않는다. 한 개에 약 50초. 팔이 `./omx start <세트> --no-leader --no-ui` 로 켜져 있어야 한다. 동시에 두 번 부르지 않는다.

## 흩어 놓은 큐브 (한 층, 최대 6개. U3)

한 잔: `./omx cube pick --count 6 --take 2 --json --set <세트>`      (6 = 지금 매트에 있는 큐브 수)
다음 잔: `./omx cube pick --count rest --take 2 --json --set <세트>`

- 결과와 종료 코드는 아래와 같다. `scattered` true, `piles` 는 큐브마다 한 줄(`high` 는 늘 1), `left` 는 매트에 남은 수.
- `rest` 는 바로 앞 실행이 끝까지 되었을 때만(`resumable` true). 남은 큐브가 기록한 자리에서 5 mm 넘게 벗어나면 움직이지 않고 거부한다. 사람이 다시 놓았으면 `--count <보이는 수>` 로 새로 시작한다. `--piles rest` 와 섞지 않는다(거부, 기록은 남는다).
- 노드가 `--take 1` 을 한 개씩 부르려면 `--count 6 --take 1`, 다음부터 `--count rest --take 1`.
- 한 개에 집게 0도 약 50초, 90도 약 65~70초(계산). 두 개에 2분을 넘을 수 있다.
- `--count` 만 주고 `--take` 가 없으면 모두 넣는다. `--count 1`(`--take` 없이)은 옛 한 개 방식이라 `left` 가 null 이다.

## 결과
표준 출력의 **마지막 줄**이 JSON 한 줄(`--json`). 같은 내용이 파일로도 남는다(큐브 하나 끝날 때마다 갱신):
`~/open_manipulator/docker/workspace/omx-data/taught/<세트>.pick_result.json`

{"state": "done", "ok": true, "exit": 0, "set": "<세트>", "started": "2026-12-26 17:30:00", "asked": 2, "placed": 2, "unsure": 0,
 "left": 4, "scattered": false, "piles": [{"u": 150.1, "v": 240.2, "high": 2}, {"u": 119.0, "v": 312.0, "high": 2}], "resumable": true, "moved": true, "warnings": [], "error": null}

- `state` running | done | stopped. 끝났는데 파일이 running 이면 죽은 것이다.
- `placed` 사진으로 확인한 개수. `unsure` 1 = 놓기까지 갔으나 확인하지 못한 큐브가 하나 있음(컵 안인지 밖인지 모름). 넣은 양은 placed ~ placed+unsure.
- `left` 컵 밖에 남은 큐브 수(기록 기준), `piles` 더미마다 사진 자리(px)와 남은 단수. 1단만 남은 더미는 `high` 1.
- `warnings` 컵 안 변화를 확신하지 못한 큐브마다 한 줄(그 큐브도 `placed` 에 들어간다). `left` 는 더미 모드가 아니거나 첫 사진 전이면 null. `resumable` 은 다 넣어 남은 것이 0이어도 true(기록이 맞다는 뜻). 그때 rest 를 부르면 움직이지 않고 거부한다.
- `moved` 팔에 명령을 하나라도 보냈는가. false 면 팔은 그대로다.
- `error` {"code": "...", "detail": "사람이 읽는 까닭"} 또는 null. 멈춘 팔은 그 자리에 힘을 준 채 있고 큐브를 쥐고 있을 수 있다.
- 종료 코드: 0 = 요청한 개수를 모두 넣음. 1 = 거부 또는 확인 실패(큐브 못 쥠, 사진이 다름). 2 = 인자·설정. 3 = 준비 안 됨(관문, 카메라). 4 = 움직이다 멈춤. 130 = 중단(Ctrl+C, SIGINT). 1과 3은 몇 개 넣은 뒤에도 나온다: 넣은 개수는 늘 JSON 으로 본다.
- JSON 줄이 없으면: 컨테이너나 팔이 꺼져 있어 시작도 못 했거나(파일의 `started` 가 이번 것이 아님) 도중에 죽은 것(이번 것인데 running). 어느 쪽이든 자동으로 다시 부르지 않는다.
- 중단하려면 `./omx` 프로세스에 SIGINT. 마지막 줄이 안 나올 수 있으니 결과 파일을 읽는다.
