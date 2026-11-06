#pragma once

#include "SSFROffscreenSet.h"
#include "../../CGLib/VulkanGraphics/VulkanContext.h"
#include "../../CGLib/VulkanGraphics/VulkanCommandPool.h"
#include <filesystem>
#include <fstream>

namespace Phantom {

// Diagnostic only. Call on the render thread, outside a render pass, before
// recording the next frame. Each copy waits and restores the sampled layout.
inline bool dumpSSFRTarget(const VKG::VulkanContext& ctx,
                           const VKG::VulkanCommandPool& pool,
                           const VKG::VulkanOffscreen& target,
                           const std::filesystem::path& path)
{
    const auto extent = target.getExtent();
    const auto format = target.getColorFormat();
    if (format != VK_FORMAT_R32_SFLOAT && format != VK_FORMAT_R16G16B16A16_SFLOAT) return false;
    const VkDeviceSize size = VkDeviceSize(extent.width) * extent.height *
        (format == VK_FORMAT_R32_SFLOAT ? 4 : 8);
    VkBuffer buffer = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    const auto device = ctx.getDevice();
    auto release = [&]() {
        if (buffer) vkDestroyBuffer(device, buffer, nullptr);
        if (memory) vkFreeMemory(device, memory, nullptr);
    };
    VkBufferCreateInfo info{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    info.size = size;
    info.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (vkCreateBuffer(device, &info, nullptr, &buffer) != VK_SUCCESS) return false;
    VkMemoryRequirements requirements{};
    vkGetBufferMemoryRequirements(device, buffer, &requirements);
    auto type = ctx.findMemoryType(requirements.memoryTypeBits,
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    if (!type) { release(); return false; }
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = requirements.size;
    allocation.memoryTypeIndex = *type;
    if (vkAllocateMemory(device, &allocation, nullptr, &memory) != VK_SUCCESS ||
        vkBindBufferMemory(device, buffer, memory, 0) != VK_SUCCESS) { release(); return false; }
    auto cmd = pool.beginSingleTimeCommands();
    if (!cmd) { release(); return false; }
    VkImageMemoryBarrier barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
    barrier.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_SHADER_READ_BIT;
    barrier.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
    barrier.oldLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    barrier.image = target.getColorImage();
    barrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
        0, 0, nullptr, 0, nullptr, 1, &barrier);
    VkBufferImageCopy copy{};
    copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    copy.imageExtent = {extent.width, extent.height, 1};
    vkCmdCopyImageToBuffer(cmd, barrier.image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, buffer, 1, &copy);
    barrier.srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
    barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    barrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    barrier.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
        0, 0, nullptr, 0, nullptr, 1, &barrier);
    if (!pool.endSingleTimeCommands(cmd)) { release(); return false; }
    void* data = nullptr;
    if (vkMapMemory(device, memory, 0, size, 0, &data) != VK_SUCCESS) { release(); return false; }
    std::ofstream output(path, std::ios::binary);
    output.write(static_cast<const char*>(data), static_cast<std::streamsize>(size));
    output.close();
    const bool ok = bool(output);
    vkUnmapMemory(device, memory);
    release();
    if (!ok) return false;
    std::ofstream meta(path.string() + ".json");
    meta << "{\"width\":" << extent.width << ",\"height\":" << extent.height
         << ",\"format\":" << int(format) << ",\"dtype\":\""
         << (format == VK_FORMAT_R32_SFLOAT ? "<f4" : "<f2")
         << "\",\"channels\":" << (format == VK_FORMAT_R32_SFLOAT ? 1 : 4) << "}";
    meta.close();
    return bool(meta);
}

} // namespace Phantom
