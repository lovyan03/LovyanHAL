# External IC drivers

Drivers for ICs outside the microcontroller, by function: `display/` and `touch/`.
Shared machinery stays in `hal/display/` and `hal/input/`, and the wiring of a product in `boards/`.

| IC | Header | Tried on |
|---|---|---|
| CO5300 | `display/co5300.hpp` | hardware |
| ILI9342E | `display/ili9342e.hpp` | hardware |
| ST7789 (identification only) | `display/st7789.hpp` | host tests |
| CHSC6540 | `touch/chsc6540.hpp` | host tests |
| CST3530 | `touch/cst3530.hpp` | hardware |
| CST816D | `touch/cst820.hpp` | build |
| CST816S | `touch/cst820.hpp` | nothing yet |
| CST820 | `touch/cst820.hpp` | hardware |
| CST9217 | `touch/cst9217.hpp` | host tests |
| FT6336U | `touch/ft6336u.hpp` | hardware |
| GT911 | `touch/gt911.hpp` | hardware |
| ST7121, ST7123 (built-in touch) | `touch/st7123.hpp` | hardware |
| XPT2046 | `touch/xpt2046.hpp` | host tests |

## Adding a driver

- Name the file and the types after the one part number the driver was written for: the IC on the
  board at hand. Read its ID register if it has one. Do not use a family name or a wildcard such as
  `st712x`. Nobody knows at that point which part stands for the family, and similar numbers can be
  different designs: the FT6336U is not an FT5x06.
- State the parts that work, and how each was tried, on the `Supported:` line at the top of the header
  and in the table above. When another part works with the same driver, add it there and keep the name.
  When it needs different handling, add a driver under its own part number.
- An IC with a display controller and a touch controller gets one driver in each folder. The board owns
  what they share, such as the reset line.
- Setup values that belong to an LCD module rather than to its controller go to the board that uses it.
