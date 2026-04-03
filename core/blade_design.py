import argparse

from .blade_section import BladeSection
from .blade_geometry import Blade3D, BladeSurfaceBuilder
from .data_loader import load_section_data
from .exporter import generate_occ_shape, export_to_step

# 命令行入口：读取 Excel 截面数据并生成 3D 叶片

__all__ = [
    "BladeSection",
    "Blade3D",
    "BladeSurfaceBuilder",
    "load_section_data",
    "generate_occ_shape",
    "export_to_step",
]


# 命令行入口：解析参数并生成 3D 叶片
def main():
    # 解析命令行参数
    parser = argparse.ArgumentParser(description="Turbine Blade Design & 3D Generation")

    # 输入/输出参数
    parser.add_argument("--excel", type=str, required=True, help="Excel file with geometry + points")
    parser.add_argument("--step", type=str, help="Output STEP filename (e.g. blade.step)")

    # 截面叠加参数
    parser.add_argument("--spacing", type=float, default=5.0, help="Section spacing along Z (mm)")
    parser.add_argument("--stagger-a-index", type=int, default=0, help="Reference section index A (0-based)")
    parser.add_argument("--stagger-a-angle", type=float, default=0.0, help="Stagger angle at index A (deg)")
    parser.add_argument("--stagger-b-index", type=int, default=None, help="Reference section index B (0-based)")
    parser.add_argument("--stagger-b-angle", type=float, default=0.0, help="Stagger angle at index B (deg)")

    # 获取参数值
    args = parser.parse_args()

    # 加载截面数据
    section_data = load_section_data(args.excel)
    if not section_data:
        print("Error: No section data found in Excel.")
        return

    # 缺省时使用最后一个截面作为 B 基准
    stagger_b_index = args.stagger_b_index
    if stagger_b_index is None:
        stagger_b_index = len(section_data) - 1

    # 构建 3D 叶片并堆叠截面
    print("Generating 3D data...")
    blade = Blade3D(
        section_data,
        spacing=args.spacing,
        stagger_a=(args.stagger_a_index, args.stagger_a_angle),
        stagger_b=(stagger_b_index, args.stagger_b_angle),
    )
    blade.stack_sections()

    # 根据是否指定输出决定导出或显示
    if args.step:
        export_to_step(blade, args.step)

    if not args.step:
        blade.plot_3d()


# 脚本直接运行时执行
if __name__ == "__main__":
    main()
