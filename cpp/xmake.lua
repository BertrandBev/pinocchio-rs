set_project("pinocchio")
set_languages("cxx20")
set_optimize("fastest")
add_rules("plugin.compile_commands.autoupdate", { outputdir = "." })

-- Libs
add_requires("pinocchio", {
    configs = { shared = false, urdf = true, python = false },
    system = false
})
add_requires("urdfdom", { configs = { shared = false }, system = false })


-- Main target
target("pinocchio")
set_kind("static")
    set_symbols("hidden")
    set_strip("all")
    add_packages("pinocchio", "urdfdom")
    set_pcxxheader("src/pcxx.h")
    add_files("src/**.cpp")
    add_includedirs(".", {public = true})
    add_includedirs("src")
    -- Compile the cxx bridge into the lib, so the crate's build script only has to link it
    on_config(function(target)
        local gendir = path.join(target:autogendir(), "cxxbridge")
        local bridge_cc = path.join(gendir, "lib.rs.cc")
        os.mkdir(path.join(gendir, "rust"))
        os.vrunv("cxxbridge", {path.join(os.projectdir(), "..", "src", "lib.rs"), "--output", bridge_cc})
        os.vrunv("cxxbridge", {"--header", "--output", path.join(gendir, "rust", "cxx.h")})
        target:add("files", bridge_cc)
        target:add("includedirs", gendir, {public = true})
    end)
    -- Flags
    add_cxxflags("-Wall", "-Wextra", "-Wpedantic")
    -- Rust links PIE executables, and not every compiler defaults to PIC
    add_cxxflags("-fPIC")
    add_cxxflags("-mmacosx-version-min=15.5")
    add_ldflags("-mmacosx-version-min=15.5")

    after_link(function(target)
        import("utils.archive.merge_staticlib")
        local static_libs = {}
        table.insert(static_libs, target:targetfile())
        for _, pkg in pairs(target:pkgs()) do
            for _, libfile in ipairs(pkg:libraryfiles() or {}) do
                if libfile:endswith(".a") or libfile:endswith(".lib") then
                    table.insert(static_libs, libfile)
                end
            end
        end
        merge_staticlib(target, target:targetfile(), static_libs)
        print("[fat-static] merged %d archives into %s", #static_libs, target:targetfile())
    end)
