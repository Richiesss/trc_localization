# trc_localization

位置推定：EKF 2 段（odom・map）＋ navsat、KISS-ICP、向きの初期化、gnss_adapter

鳥取ローバーチャレンジ 2027 のローバーのソフトの 1 機能（ROS 2 Jazzy）。
ワークスペースのそろえ方・ほかの機能とのつなぎ方（I/F 表）・試験の回し方は [trc2027-rover](https://github.com/Richiesss/trc2027-rover) を参照。

- ほかの機能とは**トピックだけ**でつなぐ（ほかの機能のファイルを import しない。`trc_msgs` だけ可、テストは `trc_sim` も可）
- トピック名・型を変えるときは、先に trc2027-rover の `docs/interface.md` を直す
