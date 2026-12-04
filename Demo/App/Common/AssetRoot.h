// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AssetRoot.h
 * @brief Resolves the demo asset root at run time, so a packaged build finds its GLBs.
 */

#pragma once

#include <cstdlib>
#include <filesystem>
#include <string>
#include <system_error>

#include <SDL3/SDL.h>

namespace Cbl::Demo
{
    namespace Detail
    {
        /** @return The `Demo/Assets` directory next to the executable, or an empty path. */
        [[nodiscard]] inline std::filesystem::path AdjacentAssetRoot() noexcept
        {
            std::filesystem::path root{};
            // SDL owns the returned string; it has to stay valid and must not be freed.
            const char* base{SDL_GetBasePath()};
            if (base != nullptr)
            {
                root = std::filesystem::path{base} / "Demo" / "Assets";
            }
            std::error_code error{};
            if (!std::filesystem::is_directory(root, error))
            {
                root.clear();
            }
            return root;
        }

        /** @return The build-time source tree, used only when no packaged root exists. */
        [[nodiscard]] inline std::string BuildTreeAssetRoot() noexcept
        {
#ifdef CBL_DEMO_ASSET_DIR
            return std::string{CBL_DEMO_ASSET_DIR};
#else
            return std::string{"Demo/Assets"};
#endif
        }
    }  // namespace Detail

    /**
     * @brief Return the absolute demo asset root.
     *
     * Resolution order: the `CBL_ASSET_DIR` environment variable, the `Demo/Assets`
     * directory next to the executable, then the build-time source tree. A packaged
     * build therefore runs from any working directory, and a source build keeps
     * reading the checked-out assets.
     */
    [[nodiscard]] inline const std::string& AssetRoot() noexcept
    {
        static const std::string root{[]() -> std::string
                                      {
                                          const char* override{std::getenv("CBL_ASSET_DIR")};
                                          if ((override != nullptr) && (override[0] != '\0'))
                                          {
                                              return std::string{override};
                                          }
                                          const std::filesystem::path adjacent{Detail::AdjacentAssetRoot()};
                                          if (!adjacent.empty())
                                          {
                                              return adjacent.string();
                                          }
                                          return Detail::BuildTreeAssetRoot();
                                      }()};
        return root;
    }
}  // namespace Cbl::Demo
