import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import math
# 通过三个点生成平面
def generate_plane_from_three_points(p1, p2, p3):
    """
    根据三个空间点生成平面方程
    
    参数:
    p1, p2, p3: 三个点的坐标，格式为 [x, y, z]
    
    返回:
    A, B, C, D: 平面方程 Ax + By + Cz + D = 0 的系数
    normal_vector: 法向量
    """
    # 将点转换为numpy数组
    p1 = np.array(p1)
    p2 = np.array(p2)
    p3 = np.array(p3)
    
    # 计算两个向量
    v1 = p2 - p1
    v2 = p3 - p1
    
    # 计算法向量（叉积）
    normal_vector = np.cross(v1, v2)
    
    # 归一化法向量
    normal_vector_norm = normal_vector / np.linalg.norm(normal_vector)
    
    # 计算平面方程系数
    A, B, C = normal_vector_norm
    D = -np.dot(normal_vector_norm, p1)
    
    return [A, B, C, D, normal_vector_norm]

# 通过一个平面与一个向量，返回一个垂直于该平面并经过该向量的平面
def generate_perpendicular_plane(plane, vec, point_on_vector=None):
    """
    生成一个垂直于给定平面的平面，并经过指定
    
    参数:
    A, B, C, D: 原平面方程 Ax + By + Cz + D = 0 的系数
    vec: 经过的向量，格式为 [x, y, z]
    
    返回:
    A_perp, B_perp, C_perp, D_perp: 垂直平面方程的系数
    normal_vector_perp: 垂直平面的法向量
    """
    A, B, C, D, _= plane
    # 已知平面的法向量
    plane_normal = np.array([A, B, C])
    # 给定的向量
    v = np.array(vec)
    # 计算新平面的法向量：原平面法向量与给定向量的叉积
    new_normal = np.cross(plane_normal, v)
    # 如果叉积为零向量，说明原平面法向量与给定向量平行
    if np.linalg.norm(new_normal) < 1e-10:
        raise ValueError("给定向量与原平面法向量平行，无法确定唯一的垂直平面")
    # 归一化新法向量
    new_normal = new_normal / np.linalg.norm(new_normal)

    # 如果未提供点，使用原点
    if point_on_vector is None:
        point_on_vector = np.array([0, 0, 0])
    else:
        point_on_vector = np.array(point_on_vector)

    # 计算新平面方程系数
    new_A, new_B, new_C = new_normal
    # point_on_vector = np.array(point_on_vector)
    new_D = -np.dot(new_normal, point_on_vector)
    Plane = [new_A, new_B, new_C, new_D, new_normal]
    if new_A>0:
        Plane = [-new_A, -new_B, -new_C, -new_D, -new_normal]
    return Plane

# 可视化三个点与平面
def plot_plane_and_points(p1, p2, p3, plane, size=10):
    """
    绘制平面和三个点
    
    参数:
    p1, p2, p3: 三个点的坐标
    A, B, C, D: 平面方程系数
    size: 绘图范围
    """
    A, B, C, D, _ = plane
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')
    
    # 绘制三个点
    points = [p1, p2, p3]
    colors = ['red', 'green', 'blue']
    labels = ['P1', 'P2', 'P3']
    
    for i, point in enumerate(points):
        ax.scatter(point[0], point[1], point[2], 
                  c=colors[i], s=100, label=labels[i])
    
    # 生成平面网格
    xx, yy = np.meshgrid(np.linspace(-size, size, 20), 
                         np.linspace(-size, size, 20))
    
    # 计算对应的z值 (如果C不为0)
    if abs(C) > 1e-10:
        zz = (-A * xx - B * yy - D) / C
    else:
        # 如果平面是垂直的，使用y或x来计算
        if abs(B) > 1e-10:
            zz = xx  # 这里用xx作为z轴，实际绘制时会调整
            yy = (-A * xx - C * zz - D) / B
        else:
            zz = yy  # 这里用yy作为z轴
            xx = (-B * yy - C * zz - D) / A
    
    # 绘制平面
    ax.plot_surface(xx, yy, zz, alpha=0.5, color='orange')
    
    # 绘制法向量
    A_norm, B_norm, C_norm, D_norm, normal_vector = generate_plane_from_three_points(p1, p2, p3)
    center = np.mean([p1, p2, p3], axis=0)
    ax.quiver(center[0], center[1], center[2], 
              normal_vector[0], normal_vector[1], normal_vector[2],
              length=5, color='purple', label='Normal Vector')
    
    # 设置图形属性
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.set_title('空间平面生成')
    ax.legend()
    
    # 设置相等的坐标轴比例
    max_range = size
    ax.set_xlim([-max_range, max_range])
    ax.set_ylim([-max_range, max_range])
    ax.set_zlim([-max_range, max_range])
    
    plt.tight_layout()
    plt.show()

def point_to_plane_distance(point, A, B, C, D):
    """
    计算点到平面的距离
    
    参数:
    point: 点的坐标 [x, y, z]
    A, B, C, D: 平面方程系数
    
    返回:
    distance: 点到平面的距离
    """
    x, y, z = point
    numerator = abs(A*x + B*y + C*z + D)
    denominator = np.sqrt(A**2 + B**2 + C**2)
    return numerator / denominator

def plot_points(ax, points, colors=None, labels=None, size=20):
    """
    在3D坐标系中绘制多个点
    
    参数:
    ax: matplotlib 3D坐标轴对象
    points: 点的列表，每个点为 [x, y, z]
    colors: 点的颜色列表
    labels: 点的标签列表
    """
    if colors is None:
        colors = ['red', 'green', 'blue', 'orange', 'purple']
    
    if labels is None:
        labels = [f'P{i+1}' for i in range(len(points))]

    for i, point in enumerate(points):
        color = colors[i % len(colors)]
        label = labels[i] if i < len(labels) else f'P{i+1}'
        ax.scatter(point[0], point[1], point[2], 
                  c=color, s=size, label=label)

def plot_vector(ax, vector, start_point=None, color='orange', label='Vector', length_scale=1.0):
    """
    在给定的3D坐标轴上绘制向量
    
    参数:
    ax: matplotlib 3D坐标轴对象
    vector: 向量 [x, y, z]
    start_point: 向量起点，默认为原点
    color: 向量颜色
    label: 向量标签
    length_scale: 向量长度缩放因子
    """
    if start_point is None:
        start_point = [0, 0, 0]
    
    # 缩放向量
    scaled_vector = np.array(vector) * length_scale
    
    ax.quiver(start_point[0], start_point[1], start_point[2],
              scaled_vector[0], scaled_vector[1], scaled_vector[2],
              color=color, linewidth=2, arrow_length_ratio=0.1, label=label)

def plot_plane(ax, plane, size=10, color='blue', alpha=0.3, label='平面'):
    """
    在给定的3D坐标轴上绘制平面
    
    参数:
    ax: matplotlib 3D坐标轴对象
    plane: 平面信息 [A, B, C, D, normal_vector]
    size: 平面大小
    color: 平面颜色
    alpha: 透明度
    label: 平面标签
    """
    A, B, C, D, _ = plane
    
    # 生成网格
    x = np.linspace(-size, size, 20)
    y = np.linspace(-size, size, 20)
    xx, yy = np.meshgrid(x, y)
    
    # 计算对应的z值 (如果C不为0)
    if abs(C) > 1e-10:
        zz = (-A * xx - B * yy - D) / C
        ax.plot_surface(xx, yy, zz, alpha=alpha, color=color, label=label)
    else:
        # 如果平面是垂直的，使用y或x来计算
        if abs(B) > 1e-10:
            zz = xx  # 这里用xx作为z轴
            yy = (-A * xx - C * zz - D) / B
            ax.plot_surface(xx, yy, zz, alpha=alpha, color=color, label=label)
        else:
            zz = yy  # 这里用yy作为z轴
            xx = (-B * yy - C * zz - D) / A
            ax.plot_surface(xx, yy, zz, alpha=alpha, color=color, label=label)

# 创建3D坐标轴
def create_3d_plot(figsize=(12, 10), title='3D可视化'):
    """
    创建3D坐标轴
    
    参数:
    figsize: 图形大小
    title: 图形标题
    
    返回:
    fig, ax: 图形和坐标轴对象
    """
    fig = plt.figure(figsize=figsize)
    ax = fig.add_subplot(111, projection='3d')
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.set_title(title)
    
    return fig, ax

# 设置坐标轴范围
def set_axis_limits(ax, size=10):
    """
    设置3D坐标轴范围
    
    参数:
    ax: matplotlib 3D坐标轴对象
    size: 坐标轴范围
    """
    ax.set_xlim([-size, size])
    ax.set_ylim([-size, size])
    ax.set_zlim([-size, size])

# 将向量投影到平面上
def project_vector_to_plane(vector, plane, point_on_vector=None):
    """
    将向量投影到平面上，得到投影后的向量
    
    参数:
    vector: 要投影的向量 [x, y, z]
    plane: 平面信息 [A, B, C, D, normal_vector]
    point_on_vector: 向量起点，默认为原点
    
    返回:
    projected_vector: 投影后的向量
    projection_point: 投影点的坐标（向量终点在平面上的投影）
    """
    # 提取平面信息
    A, B, C, D, plane_normal = plane
    
    # 如果未提供向量起点，使用原点
    if point_on_vector is None:
        point_on_vector = np.array([0, 0, 0])
    else:
        point_on_vector = np.array(point_on_vector)
    
    # 向量终点
    vector_end = point_on_vector + np.array(vector)
    
    # 计算向量终点到平面的投影点
    # 使用点法式投影公式: P_proj = P - (A*x + B*y + C*z + D) * [A, B, C]
    x, y, z = vector_end
    numerator = A*x + B*y + C*z + D
    denominator = A**2 + B**2 + C**2
    
    # 计算投影点坐标
    projection_point = vector_end - (numerator / denominator) * np.array([A, B, C])
    
    # 计算投影向量
    projected_vector = projection_point - point_on_vector
    
    return projected_vector

# 计算同一平面上向量的夹角
def Calculate_Vector_Angle(self, vec1, vec2, plane = None):
    if plane is not None:
        # 将向量投影到平面上
        vec1 = project_vector_to_plane(vec1, plane)
        vec2 = project_vector_to_plane(vec2, plane)
    unit_vec1 = vec1 / np.linalg.norm(vec1)
    unit_vec2 = vec2 / np.linalg.norm(vec2)

    dot_product = np.dot(unit_vec1, unit_vec2)
    # 防止数值误差导致的acos输入超出[-1, 1]范围
    dot_product = np.clip(dot_product, -1.0, 1.0)
    angle = np.arccos(dot_product)

    # 判断顺逆时针
    if plane is not None:
        # 如果有平面，使用平面法向量来判断
        A, B, C, D, _ = plane
        plane_normal = np.array([A, B, C])
        plane_normal = plane_normal / np.linalg.norm(plane_normal)
        
        # 计算叉积
        cross_product = np.cross(unit_vec1, unit_vec2)
        
        # 判断叉积方向与平面法向量的关系
        if np.dot(cross_product, plane_normal) > 0:
            # 叉积与法向量同向，逆时针
            return angle
        else:
            # 叉积与法向量反向，顺时针
            return -angle
    else:
        # 如果没有平面，使用默认的3D空间判断
        # 这里需要一个参考轴来判断方向
        # 使用Z轴作为默认参考
        reference_axis = np.array([0, 0, 1])
        
        # 计算叉积
        cross_product = np.cross(unit_vec1, unit_vec2)
        
        # 判断叉积方向与参考轴的关系
        if np.dot(cross_product, reference_axis) > 0:
            return angle
        else:
            return -angle
    return angle# 返回弧度值
 

# 示例使用
if __name__ == "__main__":
    # 定义三个点
    point1 = [1, 0, 0]
    point2 = [0, 1, 0]
    point3 = [0, 0, 0]
    
    print("Three Points:")
    print(f"P1: {point1}")
    print(f"P2: {point2}")
    print(f"P3: {point3}")
    
    # 生成平面
    plane = generate_plane_from_three_points(point1, point2, point3)
    A, B, C, D, normal_vector = plane
    print(f"\n原平面方程: {A:.4f}x + {B:.4f}y + {C:.4f}z + {D:.4f} = 0")
    print(plane)
    # 生成垂直平面
    vector = [1, 1, 1]
    point_on_vector = [0, 0, 0]  # 向量起点
    new_plane = generate_perpendicular_plane(plane, vector, point_on_vector)
    new_A, new_B, new_C, new_D, new_normal = new_plane
    print(f"新平面方程: {new_A:.4f}x + {new_B:.4f}y + {new_C:.4f}z + {new_D:.4f} = 0")
    print(new_plane)
    # 验证新平面是否垂直于原平面
    dot_product = np.dot(normal_vector, new_normal)
    print(f"\n验证垂直性:")
    print(f"原平面法向量: ({normal_vector[0]:.4f}, {normal_vector[1]:.4f}, {normal_vector[2]:.4f})")
    print(f"新平面法向量: ({new_normal[0]:.4f}, {new_normal[1]:.4f}, {new_normal[2]:.4f})")
    print(f"法向量点积: {dot_product:.10f} (应该接近0)")

    # 验证向量是否在新平面内
    vec_dot = np.dot(new_normal, vector)
    print(f"\n验证向量是否在新平面内:")
    print(f"向量: {vector}")
    print(f"向量与新法向量点积: {vec_dot:.10f} (应该接近0)")

    # 创建3D坐标轴
    fig, ax = create_3d_plot(title='完整的3D可视化')

    # 绘制三个点
    plot_points(ax, [point1, point2, point3], 
                colors=['red', 'green', 'blue'], 
                labels=['P1', 'P2', 'P3'])
    
    # 绘制原平面
    plot_plane(ax, plane, size=5, color='blue', alpha=0.3, label='原平面')
    
    # 绘制新平面
    plot_plane(ax, new_plane, size=5, color='red', alpha=0.3, label='新平面')
    
    # 绘制原平面法向量
    center = np.mean([point1, point2, point3], axis=0)
    # plot_vector(ax, normal_vector, start_point=center, color='purple', 
    #             label='原平面法向量', length_scale=2)
    
     # 绘制给定向量
    plot_vector(ax, vector, start_point=point_on_vector, color='orange', 
               label='给定向量', length_scale=2)
    
    # 将向量投影到新平面
    projected_vector = project_vector_to_plane(vector, plane, point_on_vector)
    print(projected_vector)
    plot_vector(ax, projected_vector, start_point=point_on_vector, color='orange', 
               label='给定向量', length_scale=1)
    # 设置坐标轴范围
    set_axis_limits(ax, size=5)
    
    # 添加图例
    # ax.legend()
    
    # 显示图形
    plt.tight_layout()
    plt.show()