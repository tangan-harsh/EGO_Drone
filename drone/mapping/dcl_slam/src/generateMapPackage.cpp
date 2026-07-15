#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <vector>

#include <Eigen/Dense>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

struct KeyframeRecord
{
	int index = 0;
	double timestamp = 0.0;
	int robot_id = 0;
	std::string robot_name;
	std::string frame_id;
	Eigen::Vector3f translation = Eigen::Vector3f::Zero();
	Eigen::Quaternionf rotation = Eigen::Quaternionf::Identity();
	std::string keyframe_pcd;
	std::string descriptor_file;
};

/**
 * @brief 按逗号分隔CSV行字符串
 * @param line 输入的一行CSV字符串
 * @return 分隔后的字符串数组
 */
static std::vector<std::string> splitCsvLine(const std::string& line)
{
	std::vector<std::string> result;
	std::stringstream ss(line);
	std::string item;
	while(std::getline(ss, item, ','))
	{
		result.push_back(item);
	}
	return result;
}

/**
 * @brief 确保目录路径存在，如果不存在则递归创建（类似于 mkdir -p）
 * @param path 需要保证存在的目录路径
 * @return 成功创建或已存在返回 true，否则返回 false
 */
static bool ensureDirectory(const std::string& path)
{
	if(path.empty())
	{
		return false;
	}

	std::string current;
	size_t pos = 0;
	if(path[0] == '/')
	{
		current = "/";
		pos = 1;
	}

	while(pos <= path.size())
	{
		size_t next = path.find('/', pos);
		std::string part = path.substr(pos, next == std::string::npos ? std::string::npos : next - pos);
		if(!part.empty())
		{
			if(current.size() > 1 && current.back() != '/')
			{
				current += "/";
			}
			current += part;
			if(::mkdir(current.c_str(), 0755) != 0 && errno != EEXIST)
			{
				return false;
			}
		}
		if(next == std::string::npos)
		{
			break;
		}
		pos = next + 1;
	}

	return true;
}

/**
 * @brief 拼接基础路径和相对路径
 * @param base 基础路径
 * @param relative 相对路径/文件名
 * @return 拼接后的完整路径
 */
static std::string joinPath(const std::string& base, const std::string& relative)
{
	if(base.empty())
	{
		return relative;
	}
	if(relative.empty())
	{
		return base;
	}
	if(relative[0] == '/')
	{
		return relative;
	}
	if(base.back() == '/')
	{
		return base + relative;
	}
	return base + "/" + relative;
}

/**
 * @brief 将索引格式化为固定长度的字符串（用0填充，如：1 -> "000001"）
 * @param index 输入的整数索引
 * @return 格式化后的6位对齐字符串
 */
static std::string formatIndex(const int index)
{
	std::ostringstream oss;
	oss << std::setw(6) << std::setfill('0') << index;
	return oss.str();
}

/**
 * @brief 将关键帧记录中的位姿（平移和四元数）转换为 4x4 齐次变换矩阵
 * @param record 关键帧记录
 * @return Eigen::Matrix4f 4x4 位姿变换矩阵
 */
static Eigen::Matrix4f poseToMatrix(const KeyframeRecord& record)
{
	Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
	transform.block<3, 3>(0, 0) = record.rotation.normalized().toRotationMatrix();
	transform.block<3, 1>(0, 3) = record.translation;
	return transform;
}

/**
 * @brief 从优化后的 CSV 文件中加载所有关键帧数据，并按时间/索引进行排序
 * @param csv_path CSV 文件的路径 (keyframes_optimized.csv)
 * @param records 引用传递，用于存储解析出的关键帧记录集合
 * @return 加载成功且有数据返回 true，读取失败或文件为空返回 false
 */
static bool loadKeyframes(const std::string& csv_path, std::vector<KeyframeRecord>& records)
{
	std::ifstream in(csv_path);
	if(!in.is_open())
	{
		std::cerr << "Failed to open " << csv_path << std::endl;
		return false;
	}

	std::string line;
	std::getline(in, line);
	while(std::getline(in, line))
	{
		if(line.empty())
		{
			continue;
		}

		std::vector<std::string> cols = splitCsvLine(line);
		if(cols.size() != 14)
		{
			std::cerr << "Skip malformed CSV line: " << line << std::endl;
			continue;
		}

		KeyframeRecord record;
		record.index = std::stoi(cols[0]);
		record.timestamp = std::stod(cols[1]);
		record.robot_id = std::stoi(cols[2]);
		record.robot_name = cols[3];
		record.frame_id = cols[4];
		record.translation.x() = std::stof(cols[5]);
		record.translation.y() = std::stof(cols[6]);
		record.translation.z() = std::stof(cols[7]);
		record.rotation = Eigen::Quaternionf(
			std::stof(cols[11]),
			std::stof(cols[8]),
			std::stof(cols[9]),
			std::stof(cols[10]));
		record.keyframe_pcd = cols[12];
		record.descriptor_file = cols[13];
		records.push_back(record);
	}

	std::sort(records.begin(), records.end(), [](const KeyframeRecord& lhs, const KeyframeRecord& rhs) {
		return lhs.index < rhs.index;
	});
	return !records.empty();
}

/**
 * @brief 加载关键帧对应的 PCD 点云文件，并将其通过位姿变换到全局世界坐标系下
 * @param map_dir 查找 PCD 文件的根地图目录
 * @param record 包含点云文件名和全局位姿的关键帧记录
 * @param transformed 输出的已经转换到全局坐标系的点云指针
 * @return 成功加载并进行变换返回 true，无法读取文件返回 false
 */
static bool loadTransformedKeyframe(
	const std::string& map_dir,
	const KeyframeRecord& record,
	pcl::PointCloud<pcl::PointXYZI>::Ptr transformed)
{
	pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
	const std::string pcd_path = joinPath(map_dir, record.keyframe_pcd);
	if(pcl::io::loadPCDFile(pcd_path, *cloud) != 0)
	{
		std::cerr << "Failed to load " << pcd_path << std::endl;
		return false;
	}

	pcl::transformPointCloud(*cloud, *transformed, poseToMatrix(record));
	return true;
}

/**
 * @brief 主程序：读取关键帧与点云数据，生成全局稠密/稀疏地图，以及沿轨迹的局部子图 (submaps)
 * @param argc 参数个数
 * @param argv 参数列表：<map_dir> [submap_half_window=5] [leaf_size=0.2]
 * @return int 执行状态码 (0 表示成功)
 */
int main(int argc, char** argv)
{
	if(argc < 2)
	{
		std::cerr << "Usage: dcl_slam_generate_map_package <map_dir> [submap_half_window=5] [leaf_size=0.2]" << std::endl;
		return 1;
	}

	const std::string map_dir = argv[1];
	const int submap_half_window = argc >= 3 ? std::max(0, std::atoi(argv[2])) : 5;
	const float leaf_size = argc >= 4 ? std::max(0.01f, static_cast<float>(std::atof(argv[3]))) : 0.2f;

	std::vector<KeyframeRecord> records;
	if(!loadKeyframes(joinPath(map_dir, "keyframes_optimized.csv"), records))
	{
		return 1;
	}

	ensureDirectory(joinPath(map_dir, "submaps"));

	pcl::PointCloud<pcl::PointXYZI>::Ptr global_raw(new pcl::PointCloud<pcl::PointXYZI>());
	std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> transformed_keyframes(records.size());
	for(size_t i = 0; i < records.size(); ++i)
	{
		transformed_keyframes[i].reset(new pcl::PointCloud<pcl::PointXYZI>());
		if(!loadTransformedKeyframe(map_dir, records[i], transformed_keyframes[i]))
		{
			return 1;
		}
		*global_raw += *transformed_keyframes[i];
	}

	pcl::io::savePCDFileBinary(joinPath(map_dir, "global_map_raw.pcd"), *global_raw);

	pcl::PointCloud<pcl::PointXYZI>::Ptr global_ds(new pcl::PointCloud<pcl::PointXYZI>());
	pcl::VoxelGrid<pcl::PointXYZI> voxel;
	voxel.setLeafSize(leaf_size, leaf_size, leaf_size);
	voxel.setInputCloud(global_raw);
	voxel.filter(*global_ds);
	pcl::io::savePCDFileBinary(joinPath(map_dir, "global_map_ds.pcd"), *global_ds);

	for(size_t i = 0; i < records.size(); ++i)
	{
		pcl::PointCloud<pcl::PointXYZI>::Ptr submap_raw(new pcl::PointCloud<pcl::PointXYZI>());
		const int begin = std::max<int>(0, static_cast<int>(i) - submap_half_window);
		const int end = std::min<int>(static_cast<int>(records.size()) - 1, static_cast<int>(i) + submap_half_window);
		for(int j = begin; j <= end; ++j)
		{
			*submap_raw += *transformed_keyframes[j];
		}

		pcl::PointCloud<pcl::PointXYZI>::Ptr submap_ds(new pcl::PointCloud<pcl::PointXYZI>());
		voxel.setInputCloud(submap_raw);
		voxel.filter(*submap_ds);
		pcl::io::savePCDFileBinary(joinPath(map_dir, "submaps/" + formatIndex(records[i].index) + ".pcd"), *submap_ds);
	}

	std::cout << "Generated " << records.size() << " submaps, global_map_raw.pcd and global_map_ds.pcd under "
		<< map_dir << std::endl;
	return 0;
}
