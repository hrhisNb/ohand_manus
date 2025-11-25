import curses
import time

def main(stdscr):
    # 初始化curses
    curses.curs_set(0)  # 隐藏光标
    
    a, b, c = 100, 200, 300
    
    while True:
        stdscr.clear()
        
        # 打印信息
        stdscr.addstr(0, 0, f"Num = {a}")
        stdscr.addstr(1, 0, f"Num = {b}")
        stdscr.addstr(2, 0, f"Num = {c}")
        
        stdscr.refresh()
        
        # 更新变量
        a = 1
        b = 2
        c = 3
        
        # time.sleep(0.5)

# 运行curses应用
curses.wrapper(main)

