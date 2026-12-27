# Copyright (c) 2026 Uwe Fechner
# SPDX-License-Identifier: MPL-2.0

# The kite_settings file: errors for wrong entries, the parts of the kite, and the lengths of the tapes.

using Pkg
if dirname(Pkg.project().path) in (dirname(@__DIR__), joinpath(dirname(@__DIR__), "examples"))  # examples: after the menu
    Pkg.activate(@__DIR__)
end

using KiteUtils: Settings
using SingleLineKites, SymbolicAWEModels2, Test
using SingleLineKites: KiteParts, depower_to_length, length_to_depower, lengths_to_steering, steering_to_lengths, tape_lengths

@testset "kite settings" begin
    folder = joinpath(pkgdir(SingleLineKites), "data", "2plate")
    file = read(joinpath(folder, "kite_settings.yaml"), String)
    """The config of the file of the two-plate kite with these replacements."""
    function changed(replacements...)
        path = joinpath(mktempdir(), "kite.yaml")
        write(path, replace(file, replacements...))
        return KiteConfig(path)
    end
    definition, _ = load_authoring(joinpath(folder, "particle_structural_geometry.yaml");
                                   set = Settings(joinpath(folder, "system.yaml")))
    config = changed()
    parts = KiteParts(config, definition)
    with_depower = ("depower: null" => "depower: te_center", "steering_gain: 0.2" => "steering_gain: 0.2\n    " *
                    "depower_l0: 2.8\n    depower_gain: 0.5")

    @testset "parts" begin
        @test config.name == "2plate"
        @test config.components.depower === nothing
        names = [definition.points[parts.kcu].name, definition.segments[parts.steering_left].name,
                 definition.segments[parts.steering_right].name]
        @test names == [:kcu, :kcu_steering_left, :kcu_steering_right]
        @test parts.depower == 0
        by_index = changed("kcu: kcu " => "kcu: $(parts.kcu) ",
                           "steering_left: kcu_steering_left" => "steering_left: $(parts.steering_left)",
                           "steering_right: kcu_steering_right" => "steering_right: $(parts.steering_right)")
        @test by_index.components.kcu === parts.kcu
        @test KiteParts(by_index, definition) == parts
        @test definition.segments[KiteParts(changed(with_depower...), definition).depower].name == :te_center
    end

    @testset "errors name the file and the key" begin
        for (replacement, message) in (
                "  name: 2plate\n" => "`kite_settings` has no key `name`",
                "    kcu: kcu  " => "    # kcu" => "`components` has no key `kcu`",
                "    depower: null" => "    # depower" => "`components` has no key `depower`",
                "    steering_gain: 0.2" => "    steering_gian: 0.2" => "`actuation` has no key `steering_gain`",
                "    steering_gain: 0.2" => "    steering_gain: 0.2\n    speed: 1" => "`actuation` has an unknown key `speed`",
                "    steering_gain: 0.2" => "    steering_gain: 0.2\n    depower_l0: 1" => "`components.depower` is null",
                "depower: null" => "depower: te_center" => "`actuation` has no key `depower_l0`",
                "steering_gain: 0.2" => "steering_gain: much" => "`actuation.steering_gain` must be a length",
                "steering_gain: 0.2" => "steering_gain: 0.8" => "must be larger than `steering_gain`",
                "kcu: kcu " => "kcu: 1.5 " => "`components.kcu` must be a name or an index")
            # `a => b => message` is `a => (b => message)`
            replacement, message = message isa Pair ? (replacement => first(message), last(message)) :
                                   (replacement => "", message)
            @test_throws message changed(replacement)
            @test_throws "kite.yaml" changed(replacement)
        end
        for (replacement, message) in (
                ("kcu: kcu " => "kcu: pod ") => "`components.kcu` is pod, but the geometry has no such point",
                ("steering_left: kcu_steering_left" => "steering_left: 99") => "`components.steering_left` is 99",
                ("kcu: kcu " => "kcu: le_left ") => "the tether must start at the KCU",
                ("steering_left: kcu_steering_left" => "steering_left: kcu_steering_right") => "are the same segment",
                ("steering_left: kcu_steering_left" => "steering_left: $(first(definition.tethers[1].segments))") =>
                    "is a segment of the tether")
            @test_throws message KiteParts(changed(replacement), definition)
        end
    end

    @testset "tapes" begin
        actuation = KiteActuation(; steering_l0 = 1.6, steering_gain = 1.4, depower_l0 = 0.2, depower_gain = 5.0)
        @test all(steering_to_lengths(actuation, 0.5) .≈ (0.9, 2.3))
        @test depower_to_length(actuation, 0.3) ≈ 1.7
        for value in (-1.0, -0.3, 0.0, 0.7, 1.0)
            @test lengths_to_steering(actuation, steering_to_lengths(actuation, value)...) ≈ value atol = 1e-14
            @test length_to_depower(actuation, depower_to_length(actuation, abs(value))) ≈ abs(value) atol = 1e-14
        end
        @test tape_lengths(config, parts, 0.0, 0.0) isa NTuple{2, Pair}
        @test_throws "has no depower tape" tape_lengths(config, parts, 0.1, 0.0)
    end
end
nothing
