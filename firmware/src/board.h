/* board.h : ビルドフラグ(-DBOARD_*)から対象ボードのピン定義ヘッダを選ぶ継ぎ目。
 * ボード追加時は board_<新>.h を足し、ここに分岐を1行追加する。 */
#ifndef BOARD_H
#define BOARD_H

#if defined(BOARD_ATOMS3)
#  include "board_atoms3.h"
#else
#  error "ボード未定義: platformio.ini の build_flags に -DBOARD_ATOMS3 等を指定"
#endif

#endif /* BOARD_H */
