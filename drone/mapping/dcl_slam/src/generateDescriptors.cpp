#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <vector>

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "lidarIrisDescriptor.h"

struct KeyframeRecord
{
	int index = 0;
	double timestamp = 0.0;
	int robot_id = 0;
	std::string robot_name;
	std::string keyframe_pcd;
	std::string descriptor_file;
};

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
				std::cerr << "Failed to create directory " << current << std::endl;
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

static std::string resolveWorkspacePath(const std::string& path)
{
	if(path.empty() || path[0] == '/')
	{
		return path;
	}
	return joinPath(WORKSPACE_DIR, path);
}

static std::string formatIndex(const int index)
{
	std::ostringstream oss;
	oss << std::setw(6) << std::setfill('0') << index;
	return oss.str();
}

static std::string parentDirectory(const std::string& path)
{
	const size_t slash = path.find_last_of('/');
	if(slash == std::string::npos)
	{
		return "";
	}
	if(slash == 0)
	{
		return "/";
	}
	return path.substr(0, slash);
}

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

		const std::vector<std::string> cols = splitCsvLine(line);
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
		record.keyframe_pcd = cols[12];
		record.descriptor_file = cols[13];
		if(record.descriptor_file.empty())
		{
			record.descriptor_file = "descriptors/" + formatIndex(record.index) + "_lidar_iris.bin";
		}
		records.push_back(record);
	}

	std::sort(records.begin(), records.end(), [](const KeyframeRecord& lhs, const KeyframeRecord& rhs) {
		return lhs.index < rhs.index;
	});
	return !records.empty();
}

static bool writeDescriptorBinary(
	const std::string& path,
	const int robot_id,
	const int keyframe_index,
	const std::vector<float>& descriptor_vec)
{
	const std::string parent = parentDirectory(path);
	if(!parent.empty() && !ensureDirectory(parent))
	{
		return false;
	}

	std::ofstream out(path, std::ios::out | std::ios::binary | std::ios::trunc);
	if(!out.is_open())
	{
		std::cerr << "Failed to write descriptor: " << path << std::endl;
		return false;
	}

	const uint32_t version = 1;
	const int32_t stored_robot_id = robot_id;
	const int32_t stored_keyframe_index = keyframe_index;
	const uint32_t dimension = descriptor_vec.size();
	out.write(reinterpret_cast<const char*>(&version), sizeof(version));
	out.write(reinterpret_cast<const char*>(&stored_robot_id), sizeof(stored_robot_id));
	out.write(reinterpret_cast<const char*>(&stored_keyframe_index), sizeof(stored_keyframe_index));
	out.write(reinterpret_cast<const char*>(&dimension), sizeof(dimension));
	if(!descriptor_vec.empty())
	{
		out.write(reinterpret_cast<const char*>(descriptor_vec.data()), descriptor_vec.size() * sizeof(float));
	}

	return out.good();
}

static void printUsage()
{
	std::cerr
		<< "Usage: dcl_slam_generate_descriptors <map_dir> [leaf_size=0.1] [iris_row=80] [iris_column=360] [n_scan=4]\n"
		<< "Example: ros2 run dcl_slam dcl_slam_generate_descriptors maps/site_005\n";
}

int main(int argc, char** argv)
{
	if(argc < 2)
	{
		printUsage();
		return 1;
	}

	const std::string map_dir = resolveWorkspacePath(argv[1]);
	const float leaf_size = argc >= 3 ? std::max(0.01f, static_cast<float>(std::atof(argv[2]))) : 0.1f;
	const int iris_row = argc >= 4 ? std::max(1, std::atoi(argv[3])) : 80;
	const int iris_column = argc >= 5 ? std::max(1, std::atoi(argv[4])) : 360;
	const int n_scan = argc >= 6 ? std::max(1, std::atoi(argv[5])) : 4;

	std::vector<KeyframeRecord> records;
	if(!loadKeyframes(joinPath(map_dir, "keyframes_optimized.csv"), records))
	{
		return 1;
	}

	if(!ensureDirectory(joinPath(map_dir, "descriptors")))
	{
		return 1;
	}

	const std::string index_path = joinPath(map_dir, "descriptors/index.csv");
	std::ofstream index_csv(index_path, std::ios::out | std::ios::trunc);
	if(!index_csv.is_open())
	{
		std::cerr << "Failed to write " << index_path << std::endl;
		return 1;
	}
	index_csv << "index,timestamp,robot_id,robot_name,descriptor_type,descriptor_file,dimension\n";

	lidar_iris_descriptor descriptor(
		iris_row, iris_column, n_scan, 0.35,
		0, 2, 6, 4, 18, 1.6, 0.75,
		4, 0);

	pcl::VoxelGrid<pcl::PointXYZI> voxel;
	voxel.setLeafSize(leaf_size, leaf_size, leaf_size);

	size_t generated_count = 0;
	for(const auto& record : records)
	{
		pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
		const std::string pcd_path = joinPath(map_dir, record.keyframe_pcd);
		if(pcl::io::loadPCDFile(pcd_path, *cloud) != 0)
		{
			std::cerr << "Failed to load " << pcd_path << std::endl;
			return 1;
		}

		pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_ds(new pcl::PointCloud<pcl::PointXYZI>());
		voxel.setInputCloud(cloud);
		voxel.filter(*cloud_ds);
		if(cloud_ds->empty())
		{
			std::cerr << "Downsampled cloud is empty for " << pcd_path << std::endl;
			return 1;
		}

		const std::vector<float> descriptor_vec =
			descriptor.makeAndSaveDescriptorAndKey(*cloud_ds, static_cast<int8_t>(record.robot_id), record.index);
		if(descriptor_vec.empty())
		{
			std::cerr << "Generated empty descriptor for keyframe " << record.index << std::endl;
			return 1;
		}

		const std::string descriptor_path = joinPath(map_dir, record.descriptor_file);
		if(!writeDescriptorBinary(descriptor_path, record.robot_id, record.index, descriptor_vec))
		{
			return 1;
		}

		index_csv << record.index << ","
			<< std::fixed << std::setprecision(9) << record.timestamp << ","
			<< record.robot_id << ","
			<< record.robot_name << ","
			<< "lidar_iris" << ","
			<< record.descriptor_file << ","
			<< descriptor_vec.size() << "\n";
		++generated_count;
	}

	std::cout << "Generated " << generated_count << " Lidar-Iris descriptors under "
		<< joinPath(map_dir, "descriptors") << std::endl;
	return 0;
}
