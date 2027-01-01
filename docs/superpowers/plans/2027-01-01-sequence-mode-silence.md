# sequence_node のモードの step と送信を止める step（計画）

設計書: `docs/superpowers/specs/2027-01-01-sequence-mode-silence-design.md`

- [ ] `sequence.hpp` / `.cpp`: `StepAction`（`MOVE` / `MODE` / `SILENCE`、モードの番号、値）と `ParseSequenceStep()` を足す。`mode:` と `silence` は、動かす量 0 の `MotionStep` にする。テストは `test_sequence.cpp`
- [ ] `sequence_node`: `mode_names` を `steps` より先に読む。step が進んだら、通り過ぎた step も含めて順に動作を行う。`SILENCE` の step の間は出さない。テストは `test_sequence_node.cpp`
- [ ] `config/sequence/` に `gamma_body`、`gamma_silence`、`gamma_feed`、`gamma_drive`、`gamma_spin`、`gamma_lean_drive`。全部の読み込みと、接地の並びの位置（0.13 m 以内、最後に戻る）をテストで確かめる
- [ ] README: パラメータ `steps`、「指令の並び」、YAML の表、運用上の注意
- [ ] `colcon build` → `colcon test` → `colcon test-result --verbose`

先に確かめておく、抜けやすい入力: 送信を止めている間の Ctrl-C、並びの最後がモードか送信停止の step、2 周目へのモードの持ち越し、`mode:` のあとの名前が空、値が小数。
