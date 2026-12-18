"""本機 FARO／Xsens 可視化、控制資料轉送與馬達方向顯示入口。"""

try:
    from .tracker_simulator import main
except ImportError:
    from tracker_simulator import main


if __name__ == "__main__":
    main()
