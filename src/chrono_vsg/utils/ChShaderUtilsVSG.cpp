// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2022 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Rainer Gericke
// =============================================================================

#include "chrono_vsg/utils/ChShaderUtilsVSG.h"
#include "chrono_vsg/utils/ChDataUtilsVSG.h"

namespace chrono {
namespace vsg3d {

vsg::ref_ptr<vsg::ShaderSet> createLineShaderSet(vsg::ref_ptr<const vsg::Options> options, bool skipZbuffer) {
    // vsg::info("Local LineShaderSet(", options, ")");

    vsg::ref_ptr<vsg::ShaderStage> vertexShader;
    vsg::ref_ptr<vsg::ShaderStage> fragmentShader;

    // read shader programs from source files
    vertexShader = vsg::read_cast<vsg::ShaderStage>("vsg/shaders/chronoLineShader.vert", options);
    fragmentShader = vsg::read_cast<vsg::ShaderStage>("vsg/shaders/chronoLineShader.frag", options);

    if (!vertexShader || !fragmentShader) {
        vsg::error("LineShaderSet(...) could not find shaders.");
        return {};
    }

    auto shaderSet = vsg::ShaderSet::create(vsg::ShaderStages{vertexShader, fragmentShader});

    shaderSet->addAttributeBinding("inPosition", "", 0, VK_FORMAT_R32G32B32_SFLOAT, vsg::vec3Array::create(1));
    shaderSet->addAttributeBinding("inColor", "", 1, VK_FORMAT_R32G32B32_SFLOAT, vsg::vec3Array::create(1));

    shaderSet->addPushConstantRange("pc", "", VK_SHADER_STAGE_VERTEX_BIT, 0, 128);

    if (skipZbuffer) {
        // create a DepthStencilState, disable depth test and add this to the ShaderSet::defaultGraphicsPipelineStates
        // container so it's used when setting up the TextGroup sub-graph
        auto depthStencilState = vsg::DepthStencilState::create();
        depthStencilState->depthTestEnable = VK_FALSE;
        shaderSet->defaultGraphicsPipelineStates.push_back(depthStencilState);
    }
    return shaderSet;
}

vsg::ref_ptr<vsg::ShaderSet> createPbrShaderSet(vsg::ref_ptr<const vsg::Options> options, std::shared_ptr<ChVisualMaterial> material) {
#define VIEW_DESCRIPTOR_SET 0
#define MATERIAL_DESCRIPTOR_SET 1

    // vsg::info("Local pbr_ShaderSet(", options, ")");

    vsg::ref_ptr<vsg::ShaderStage> vertexShader;
    vsg::ref_ptr<vsg::ShaderStage> fragmentShader;

    vertexShader = vsg::read_cast<vsg::ShaderStage>("vsg/shaders/chronoPbrShader.vert", options);
    fragmentShader = vsg::read_cast<vsg::ShaderStage>("vsg/shaders/chronoPbrShader.frag", options);

    if (!vertexShader || !fragmentShader) {
        vsg::error("pbr_ShaderSet(...) could not find shaders.");
        return {};
    }

    auto shaderSet = vsg::ShaderSet::create(vsg::ShaderStages{vertexShader, fragmentShader});

    shaderSet->addAttributeBinding("vsg_Vertex", "", 0, VK_FORMAT_R32G32B32_SFLOAT, vsg::vec3Array::create(1));
    shaderSet->addAttributeBinding("vsg_Normal", "", 1, VK_FORMAT_R32G32B32_SFLOAT, vsg::vec3Array::create(1));
    shaderSet->addAttributeBinding("vsg_TexCoord0", "VSG_TEXTURECOORD_0", 2, VK_FORMAT_R32G32_SFLOAT, vsg::vec2Array::create(1));
    shaderSet->addAttributeBinding("vsg_TexCoord1", "VSG_TEXTURECOORD_1", 3, VK_FORMAT_R32G32_SFLOAT, vsg::vec2Array::create(1));
    shaderSet->addAttributeBinding("vsg_TexCoord2", "VSG_TEXTURECOORD_2", 4, VK_FORMAT_R32G32_SFLOAT, vsg::vec2Array::create(1));
    shaderSet->addAttributeBinding("vsg_TexCoord3", "VSG_TEXTURECOORD_3", 5, VK_FORMAT_R32G32_SFLOAT, vsg::vec2Array::create(1));
    shaderSet->addAttributeBinding("vsg_Color", "", 6, VK_FORMAT_R32G32B32A32_SFLOAT, vsg::vec4Array::create(1), vsg::CoordinateSpace::LINEAR);

    shaderSet->addAttributeBinding("vsg_Translation_scaleDistance", "VSG_BILLBOARD", 7, VK_FORMAT_R32G32B32A32_SFLOAT, vsg::vec4Array::create(1));

    shaderSet->addAttributeBinding("vsg_Translation", "VSG_INSTANCE_TRANSLATION", 7, VK_FORMAT_R32G32B32_SFLOAT, vsg::vec3Array::create(1));
    shaderSet->addAttributeBinding("vsg_Rotation", "VSG_INSTANCE_ROTATION", 8, VK_FORMAT_R32G32B32A32_SFLOAT, vsg::quatArray::create(1));
    shaderSet->addAttributeBinding("vsg_Scale", "VSG_INSTANCE_SCALE", 9, VK_FORMAT_R32G32B32_SFLOAT, vsg::vec3Array::create(1));

    shaderSet->addAttributeBinding("vsg_JointIndices", "VSG_SKINNING", 10, VK_FORMAT_R32G32B32A32_SINT, vsg::ivec4Array::create(1));
    shaderSet->addAttributeBinding("vsg_JointWeights", "VSG_SKINNING", 11, VK_FORMAT_R32G32B32A32_SFLOAT, vsg::vec4Array::create(1));

    shaderSet->addAttributeBinding("vsg_FarVertex", "VSG_DISTANCE_MORPH", 12, VK_FORMAT_R32G32B32A32_SFLOAT, vsg::vec4Array::create(1));
    shaderSet->addAttributeBinding("vsg_FarNormal", "VSG_DISTANCE_MORPH", 13, VK_FORMAT_R32G32B32A32_SFLOAT, vsg::vec4Array::create(1));
    shaderSet->addAttributeBinding("vsg_DetailFlattening", "VSG_SURFACE_DETAIL", 14, VK_FORMAT_R32G32_SFLOAT, vsg::vec2Array::create(1));
    shaderSet->addAttributeBinding("vsg_TileNormalCoord", "VSG_TILE_NORMAL_MAP", 15, VK_FORMAT_R32G32B32A32_SFLOAT, vsg::vec4Array::create(1));

    shaderSet->addDescriptorBinding("diffuseMap", "VSG_DIFFUSE_MAP", MATERIAL_DESCRIPTOR_SET, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::ubvec4Array2D::create(1, 1, vsg::Data::Properties{VK_FORMAT_R8G8B8A8_UNORM}));
    shaderSet->addDescriptorBinding("detailMap", "VSG_DETAIL_MAP", MATERIAL_DESCRIPTOR_SET, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::ubvec4Array2D::create(1, 1, vsg::Data::Properties{VK_FORMAT_R8G8B8A8_UNORM}));
    shaderSet->addDescriptorBinding("normalMap", "VSG_NORMAL_MAP", MATERIAL_DESCRIPTOR_SET, 2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::vec3Array2D::create(1, 1, vsg::Data::Properties{VK_FORMAT_R32G32B32_SFLOAT}), vsg::CoordinateSpace::LINEAR);
    shaderSet->addDescriptorBinding("aoMap", "VSG_LIGHTMAP_MAP", MATERIAL_DESCRIPTOR_SET, 3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::floatArray2D::create(1, 1, vsg::Data::Properties{VK_FORMAT_R32_SFLOAT}));
    shaderSet->addDescriptorBinding("emissiveMap", "VSG_EMISSIVE_MAP", MATERIAL_DESCRIPTOR_SET, 4, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::ubvec4Array2D::create(1, 1, vsg::Data::Properties{VK_FORMAT_R8G8B8A8_UNORM}));
    shaderSet->addDescriptorBinding("specularMap", "VSG_SPECULAR_MAP", MATERIAL_DESCRIPTOR_SET, 5, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::ubvec4Array2D::create(1, 1, vsg::Data::Properties{VK_FORMAT_R8G8B8A8_UNORM}));
    shaderSet->addDescriptorBinding("mrMap", "VSG_METALLROUGHNESS_MAP", MATERIAL_DESCRIPTOR_SET, 6, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::vec2Array2D::create(1, 1, vsg::Data::Properties{VK_FORMAT_R32G32_SFLOAT}), vsg::CoordinateSpace::LINEAR);

    shaderSet->addDescriptorBinding("displacementMap", "VSG_DISPLACEMENT_MAP", MATERIAL_DESCRIPTOR_SET, 7, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_VERTEX_BIT,
                                    vsg::floatArray2D::create(1, 1, vsg::Data::Properties{VK_FORMAT_R32_SFLOAT}), vsg::CoordinateSpace::LINEAR);
    shaderSet->addDescriptorBinding("displacementMapScale", "VSG_DISPLACEMENT_MAP", MATERIAL_DESCRIPTOR_SET, 8, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT,
                                    vsg::vec3Value::create(1.0f, 1.0f, 1.0f));

    shaderSet->addDescriptorBinding("PbrMaterial", "", MATERIAL_DESCRIPTOR_SET, 10, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::PbrMaterialValue::create(), vsg::CoordinateSpace::LINEAR);
    shaderSet->addDescriptorBinding("texCoordIndices", "", MATERIAL_DESCRIPTOR_SET, 11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::TexCoordIndicesValue::create(), vsg::CoordinateSpace::LINEAR);

    shaderSet->addDescriptorBinding("jointMatrices", "VSG_SKINNING", MATERIAL_DESCRIPTOR_SET, 12, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT,
                                    vsg::mat4Value::create());

    shaderSet->addDescriptorBinding("distanceMorph", "VSG_DISTANCE_MORPH", MATERIAL_DESCRIPTOR_SET, 13, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT,
                                    vsg::vec4Array::create(1 + kMaxMorphRanges + kMaxMorphEases));

    shaderSet->addDescriptorBinding("surfaceDetail", "VSG_SURFACE_DETAIL", MATERIAL_DESCRIPTOR_SET, 14, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::vec4Array::create(5), vsg::CoordinateSpace::LINEAR);

    shaderSet->addDescriptorBinding("hapkeMaterial", "VSG_HAPKE", MATERIAL_DESCRIPTOR_SET, 15, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::vec4Array::create(2), vsg::CoordinateSpace::LINEAR);

    shaderSet->addDescriptorBinding("shadowHeightMap", "VSG_SHADOW_HEIGHTS", MATERIAL_DESCRIPTOR_SET, 16, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::vec2Array2D::create(1, 1, vsg::Data::Properties{VK_FORMAT_R32G32_SFLOAT}), vsg::CoordinateSpace::LINEAR);
    shaderSet->addDescriptorBinding("shadowHeightFrame", "VSG_SHADOW_HEIGHTS", MATERIAL_DESCRIPTOR_SET, 17, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::mat4Value::create(), vsg::CoordinateSpace::LINEAR);

    shaderSet->addDescriptorBinding("tileNormalMap", "VSG_TILE_NORMAL_MAP", kTileDescriptorSet, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::uintArray2D::create(1, 1, vsg::Data::Properties{VK_FORMAT_A2B10G10R10_UNORM_PACK32}), vsg::CoordinateSpace::LINEAR);
    shaderSet->addDescriptorBinding("tileBrightnessMap", "VSG_TILE_NORMAL_MAP", kTileDescriptorSet, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::ushortArray2D::create(1, 1, vsg::Data::Properties{VK_FORMAT_R16_UNORM}), vsg::CoordinateSpace::LINEAR);

    shaderSet->addDescriptorBinding("lightData", "", VIEW_DESCRIPTOR_SET, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::vec4Array::create(64));
    shaderSet->addDescriptorBinding("viewportData", "", VIEW_DESCRIPTOR_SET, 1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::vec4Value::create(0, 0, 1280, 1024));
    shaderSet->addDescriptorBinding("shadowMaps", "", VIEW_DESCRIPTOR_SET, 2, VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, 1, VK_SHADER_STAGE_FRAGMENT_BIT,
                                    vsg::floatArray3D::create(1, 1, 1, vsg::Data::Properties{VK_FORMAT_R32_SFLOAT}));
    shaderSet->addDescriptorBinding("shadowMapDirectSampler", "VSG_SHADOWS_PCSS", VIEW_DESCRIPTOR_SET, 3, VK_DESCRIPTOR_TYPE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr);
    shaderSet->addDescriptorBinding("shadowMapShadowSampler", "", VIEW_DESCRIPTOR_SET, 4, VK_DESCRIPTOR_TYPE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr);

    // additional defines
    shaderSet->optionalDefines = {"VSG_GREYSCALE_DIFFUSE_MAP", "VSG_TWO_SIDED_LIGHTING", "VSG_POINT_SPRITE", "VSG_WORKFLOW_SPECGLOSS", "VSG_SHADOWS_PCSS",
                                  "VSG_SHADOWS_SOFT",          "VSG_SHADOWS_HARD",       "SHADOWMAP_DEBUG",  "VSG_ALPHA_TEST"};

    shaderSet->addPushConstantRange("pc", "", VK_SHADER_STAGE_ALL, 0, 128);

    shaderSet->definesArrayStates.push_back(vsg::DefinesArrayState{{"VSG_INSTANCE_TRANSLATION"}, vsg::TranslationArrayState::create()});
    shaderSet->definesArrayStates.push_back(
        vsg::DefinesArrayState{{"VSG_INSTANCE_TRANSLATION", "VSG_INSTANCE_ROTATION", "VSG_INSTANCE_SCALE"}, vsg::TranslationRotationScaleArrayState::create()});
    shaderSet->definesArrayStates.push_back(vsg::DefinesArrayState{{"VSG_INSTANCE_TRANSLATION", "VSG_DISPLACEMENT_MAP"}, vsg::TranslationAndDisplacementMapArrayState::create()});
    shaderSet->definesArrayStates.push_back(vsg::DefinesArrayState{{"VSG_DISPLACEMENT_MAP"}, vsg::DisplacementMapArrayState::create()});
    shaderSet->definesArrayStates.push_back(vsg::DefinesArrayState{{"VSG_BILLBOARD"}, vsg::BillboardArrayState::create()});

    shaderSet->customDescriptorSetBindings.push_back(vsg::ViewDependentStateBinding::create(VIEW_DESCRIPTOR_SET));

    return shaderSet;
}

vsg::ref_ptr<vsg::StateGroup> createLineStateGroup(vsg::ref_ptr<const vsg::Options> options, VkPrimitiveTopology topology, float line_width, bool skipZbuffer) {
    vsg::ref_ptr<vsg::SharedObjects> sharedObjects;
    if (!sharedObjects) {
        if (options)
            sharedObjects = options->sharedObjects;
        else
            sharedObjects = vsg::SharedObjects::create();
    }

    vsg::ref_ptr<vsg::ShaderSet> activeShaderSet = createLineShaderSet(options, skipZbuffer);
    auto graphicsPipelineConfig = vsg::GraphicsPipelineConfigurator::create(activeShaderSet);

    ////auto& defines = graphicsPipelineConfig->shaderHints->defines;

    // set up graphics pipeline
    vsg::DescriptorSetLayoutBindings descriptorBindings;

    graphicsPipelineConfig->enableArray("inPosition", VK_VERTEX_INPUT_RATE_VERTEX, 12);
    graphicsPipelineConfig->enableArray("inColor", VK_VERTEX_INPUT_RATE_VERTEX, 12);

    struct SetPipelineStates : public vsg::Visitor {
        SetPipelineStates(VkPrimitiveTopology topo, float width) : topology(topo), line_width(width) {}

        void apply(vsg::Object& object) { object.traverse(*this); }
        void apply(vsg::RasterizationState& rs) { rs.lineWidth = line_width; }
        void apply(vsg::InputAssemblyState& ias) { ias.topology = topology; }
        void apply(vsg::ColorBlendState& cbs) { cbs.configureAttachments(false); }

        VkPrimitiveTopology topology;
        float line_width;
    };

    SetPipelineStates sps(topology, line_width);
    graphicsPipelineConfig->accept(sps);

    // if required initialize GraphicsPipeline/Layout etc.
    if (sharedObjects)
        sharedObjects->share(graphicsPipelineConfig, [](auto gpc) { gpc->init(); });
    else
        graphicsPipelineConfig->init();

    // create StateGroup as the root of the scene/command graph to hold the GraphicsProgram, and binding of Descriptors
    // to decorate the whole graph
    auto stateGroup = vsg::StateGroup::create();
    graphicsPipelineConfig->copyTo(stateGroup, sharedObjects);
    return stateGroup;
}

vsg::ref_ptr<vsg::StateGroup> createPbrStateGroup(vsg::ref_ptr<const vsg::Options> options,
                                                  std::shared_ptr<ChVisualMaterial> material,
                                                  bool double_faced,
                                                  bool wireframe,
                                                  float wire_width,
                                                  const ChGroundShadingVSG& ground,
                                                  vsg::ref_ptr<ChShadowHeightsVSG> shadow_heights) {
    vsg::ref_ptr<vsg::SharedObjects> sharedObjects;

    bool use_blending = (material->GetOpacity() < 1.0) || (!material->GetOpacityTexture().empty());

    if (!sharedObjects) {
        if (options)
            sharedObjects = options->sharedObjects;
        else
            sharedObjects = vsg::SharedObjects::create();
    }

    vsg::ref_ptr<vsg::ShaderSet> activeShaderSet = createPbrShaderSet(options, material);

    auto graphicsPipelineConfig = vsg::GraphicsPipelineConfigurator::create(activeShaderSet);

    auto& defines = graphicsPipelineConfig->shaderHints->defines;

    // set up graphics pipeline
    vsg::DescriptorSetLayoutBindings descriptorBindings;

    auto theScale = material->GetTextureScale();
    auto pbrMat = createPbrMaterialFromChronoMaterial(material);
    graphicsPipelineConfig->assignDescriptor("PbrMaterial", pbrMat);
    if (material->GetBSDF() == BSDFType::HAPKE)
        graphicsPipelineConfig->assignDescriptor("hapkeMaterial", createHapkeParametersFromChronoMaterial(*material));

    graphicsPipelineConfig->enableArray("vsg_Vertex", VK_VERTEX_INPUT_RATE_VERTEX, 12);
    graphicsPipelineConfig->enableArray("vsg_Normal", VK_VERTEX_INPUT_RATE_VERTEX, 12);
    graphicsPipelineConfig->enableArray("vsg_TexCoord0", VK_VERTEX_INPUT_RATE_VERTEX, 8);
    graphicsPipelineConfig->enableArray("vsg_Color", VK_VERTEX_INPUT_RATE_VERTEX, 16);
    if (ground.distance_morph) {
        graphicsPipelineConfig->enableArray("vsg_FarVertex", VK_VERTEX_INPUT_RATE_VERTEX, 16);
        graphicsPipelineConfig->enableArray("vsg_FarNormal", VK_VERTEX_INPUT_RATE_VERTEX, 16);
        graphicsPipelineConfig->assignDescriptor("distanceMorph", ground.distance_morph);
    }
    if (ground.surface_detail) {
        graphicsPipelineConfig->enableArray("vsg_DetailFlattening", VK_VERTEX_INPUT_RATE_VERTEX, 8);
        graphicsPipelineConfig->assignDescriptor("surfaceDetail", ground.surface_detail);
    }
    if (ground.tile_normal_maps) {
        graphicsPipelineConfig->enableArray("vsg_TileNormalCoord", VK_VERTEX_INPUT_RATE_VERTEX, 16);
        defines.insert("VSG_TILE_NORMAL_MAP");
    } else if (shadow_heights) {
        // The one map and frame, shared by all that is drawn
        graphicsPipelineConfig->assignTexture("shadowHeightMap", vsg::ImageInfoList{shadow_heights->GetMap()});
        graphicsPipelineConfig->assignDescriptor("shadowHeightFrame", vsg::BufferInfoList{shadow_heights->GetFrame()});
    }

    /*
    if (wireframe) {
        graphicsPipelineConfig->rasterizationState->polygonMode = VK_POLYGON_MODE_LINE;
    }
     */
    if (!use_blending) {
        // combination of color blending and two sided lighting leads to strange effects
        // graphicsPipelineConfig->rasterizationState->cullMode = VK_CULL_MODE_NONE;
        defines.insert("VSG_TWO_SIDED_LIGHTING");
    }

    if (!material->GetKdTexture().empty()) {
        auto image = vsg::read_cast<vsg::Data>(material->GetKdTexture(), options);
        if (image) {
            // color texture, authored in sRGB: an sRGB format makes the GPU decode it to linear when sampled
            image->properties.format = vsg::uNorm_to_sRGB(image->properties.format);
            auto sampler = vsg::Sampler::create();
            sampler->maxLod = static_cast<uint32_t>(std::floor(std::log2(std::max(image->width(), image->height())))) + 1;
            sampler->addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
            sampler->addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT;

            if (sharedObjects)
                sharedObjects->share(sampler);

            graphicsPipelineConfig->assignTexture("diffuseMap", image, sampler);
            pbrMat->value().diffuseFactor.set(1.0, 1.0, 1.0, pbrMat->value().alphaMask);
            pbrMat->value().baseColorFactor.set(1.0, 1.0, 1.0, pbrMat->value().alphaMask);
        } else {
            std::cerr << "createPbrStateGroup: could not read diffuse texture file <" << material->GetKdTexture() << std::endl;
        }
    }

    if (!material->GetKeTexture().empty()) {
        auto image = vsg::read_cast<vsg::Data>(material->GetKeTexture(), options);
        if (image) {
            // color texture, authored in sRGB: an sRGB format makes the GPU decode it to linear when sampled
            image->properties.format = vsg::uNorm_to_sRGB(image->properties.format);
            auto sampler = vsg::Sampler::create();
            sampler->maxLod = static_cast<uint32_t>(std::floor(std::log2(std::max(image->width(), image->height())))) + 1;
            sampler->addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
            sampler->addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT;

            if (sharedObjects)
                sharedObjects->share(sampler);

            graphicsPipelineConfig->assignTexture("emissiveMap", image, sampler);
        } else {
            std::cerr << "createPbrStateGroup: could not read emissive texture file <" << material->GetKeTexture() << std::endl;
        }
    }

    if (!material->GetKsTexture().empty()) {
        auto image = vsg::read_cast<vsg::Data>(material->GetKsTexture(), options);
        if (image) {
            // color texture, authored in sRGB: an sRGB format makes the GPU decode it to linear when sampled
            image->properties.format = vsg::uNorm_to_sRGB(image->properties.format);
            auto sampler = vsg::Sampler::create();
            sampler->maxLod = static_cast<uint32_t>(std::floor(std::log2(std::max(image->width(), image->height())))) + 1;
            sampler->addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
            sampler->addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT;

            if (sharedObjects)
                sharedObjects->share(sampler);

            graphicsPipelineConfig->assignTexture("specularMap", image, sampler);
        } else {
            std::cerr << "createPbrStateGroup: could not read specular texture file <" << material->GetKsTexture() << std::endl;
        }
    }

    if (!material->GetOpacityTexture().empty()) {
        auto image = vsg::read_cast<vsg::Data>(material->GetOpacityTexture(), options);
        // image->properties.format = vsg::sRGB_to_uNorm(image->properties.format);
        if (image) {
            auto sampler = vsg::Sampler::create();
            sampler->maxLod = static_cast<uint32_t>(std::floor(std::log2(std::max(image->width(), image->height())))) + 1;
            sampler->addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
            sampler->addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT;

            if (sharedObjects)
                sharedObjects->share(sampler);

            graphicsPipelineConfig->assignTexture("opacityMap", image, sampler);
        } else {
            std::cerr << "createPbrStateGroup: could not read opacity texture file <" << material->GetOpacityTexture() << std::endl;
        }
    }

    if (!material->GetNormalMapTexture().empty()) {
        auto image = vsg::read_cast<vsg::Data>(material->GetNormalMapTexture(), options);
        // image->properties.format = vsg::sRGB_to_uNorm(image->properties.format);
        if (image) {
            auto sampler = vsg::Sampler::create();
            sampler->maxLod = static_cast<uint32_t>(std::floor(std::log2(std::max(image->width(), image->height())))) + 1;
            sampler->addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
            sampler->addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT;

            if (sharedObjects)
                sharedObjects->share(sampler);

            graphicsPipelineConfig->assignTexture("normalMap", image, sampler);
        } else {
            std::cerr << "createPbrStateGroup: could not read normal map file <" << material->GetNormalMapTexture() << std::endl;
        }
    }

    if (!material->GetAmbientOcclusionTexture().empty()) {
        auto image = vsg::read_cast<vsg::Data>(material->GetAmbientOcclusionTexture(), options);
        // image->properties.format = vsg::sRGB_to_uNorm(image->properties.format);
        if (image) {
            auto sampler = vsg::Sampler::create();
            sampler->maxLod = static_cast<uint32_t>(std::floor(std::log2(std::max(image->width(), image->height())))) + 1;
            sampler->addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
            sampler->addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT;

            if (sharedObjects)
                sharedObjects->share(sampler);

            graphicsPipelineConfig->assignTexture("aoMap", image, sampler);
        } else {
            std::cerr << "createPbrStateGroup: could not read ambient occlusion map file <" << material->GetAmbientOcclusionTexture() << std::endl;
        }
    }

    if (!material->GetMetallicTexture().empty() && !material->GetRoughnessTexture().empty()) {
        /*
        int wM, hM, nM;
        unsigned char* metalData = stbi_load(material->GetMetallicTexture().c_str(), &wM, &hM, &nM, 1);
        int wR, hR, nR;
        unsigned char* roughData = stbi_load(material->GetRoughnessTexture().c_str(), &wR, &hR, &nR, 1);
        if (metalData && roughData) {
            if ((wM != wR) || (hM != hR)) {
                vsg::error("Metal and Roughness Textures must have the same size!");
                return {};
            }
        }

        auto texData = vsg::vec3Array2D::create(wR, hR, vsg::Data::Layout{VK_FORMAT_R32G32B32_SFLOAT});
        if (!texData) {
            vsg::error("Could not create texture data!");
            return {};
        }
        int k = 0;
        for (int j = 0; j < hR; j++) {
            for (int i = 0; i < wR; i++) {
                vsg::vec3 color(0.0f, 0.0f, 0.0f);
                float red = 0.0f;
                float green = 0.0f;
                float blue = 0.0f;
                if (roughData) {
                    green = float(roughData[k]) / 255.0f;
                }
                if (metalData) {
                    blue = float(metalData[k]) / 255.0f;
                }
                texData->set(i, j, vsg::vec3(0.0f, green, blue));
                k++;
            }
        }
        if (texData) {
            auto sampler = vsg::Sampler::create();
            sampler->maxLod =
                static_cast<uint32_t>(std::floor(std::log2(std::max(texData->width(), texData->height())))) + 1;
            sampler->addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
            sampler->addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT;

            if (sharedObjects)
                sharedObjects->share(sampler);

            graphicsPipelineConfig->assignTexture("mrMap", texData, sampler);
        }
         */
    }

    /*
    graphicsPipelineConfig->colorBlendState->attachments = vsg::ColorBlendState::ColorBlendAttachments{
        {use_blending, VK_BLEND_FACTOR_SRC_ALPHA, VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA, VK_BLEND_OP_ADD,
         VK_BLEND_FACTOR_SRC_ALPHA, VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA, VK_BLEND_OP_SUBTRACT,
         VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT}};
     */
    struct SetPipelineStates : public vsg::Visitor {
        bool wireframe;
        float wire_width;
        bool blending;
        bool double_faced;

        SetPipelineStates(bool wireframe, float wire_width, bool blending, bool double_faced)
            : wireframe(wireframe), wire_width(wire_width), blending(blending), double_faced(double_faced) {}

        void apply(vsg::Object& object) { object.traverse(*this); }
        void apply(vsg::RasterizationState& rs) {
            if (blending) {
                // Transparent objects must always render both faces
                rs.cullMode = VK_CULL_MODE_NONE;
            }
            if (double_faced) {
                rs.cullMode = VK_CULL_MODE_NONE;
            }
            if (wireframe) {
                rs.polygonMode = VK_POLYGON_MODE_LINE;
                rs.lineWidth = wire_width;
            } else {
                rs.polygonMode = VK_POLYGON_MODE_FILL;
            }
        }
        void apply(vsg::DepthStencilState& /*dss*/) {
            // Depth writes intentionally left enabled for transparent objects so they cast shadows.
            // Correct visual rendering order is ensured by vsg::DepthSorted wrapping in ShapeBuilder.
        }
        void apply(vsg::InputAssemblyState& ias) {
            // if (wireframe) ias.topology = VK_POLYGON_MODE_LINE;
        }
        void apply(vsg::ColorBlendState& cbs) { cbs.configureAttachments(blending); }
    };

    SetPipelineStates sps(wireframe, wire_width, use_blending, double_faced);
    graphicsPipelineConfig->accept(sps);

    // if required initialize GraphicsPipeline/Layout etc.
    if (sharedObjects)
        sharedObjects->share(graphicsPipelineConfig, [](auto gpc) { gpc->init(); });
    else
        graphicsPipelineConfig->init();

    // create StateGroup as the root of the scene/command graph to hold the GraphicsProgram, and binding of Descriptors
    // to decorate the whole graph
    auto stateGroup = vsg::StateGroup::create();
    graphicsPipelineConfig->copyTo(stateGroup, sharedObjects);

    return stateGroup;
}

vsg::ref_ptr<vsg::PbrMaterialValue> createPbrMaterialFromChronoMaterial(std::shared_ptr<ChVisualMaterial> chronoMat) {
    auto pbrMat = vsg::PbrMaterialValue::create();
    float alpha = chronoMat->GetOpacity();
    // Chrono colors are authored in sRGB; the shader computes lighting in linear space
    pbrMat->value().baseColorFactor = vsg::vec4CHLinear(chronoMat->GetDiffuseColor(), alpha);
    pbrMat->value().emissiveFactor = vsg::vec4CHLinear(chronoMat->GetEmissiveColor(), alpha);
    pbrMat->value().specularFactor = vsg::vec4CHLinear(chronoMat->GetSpecularColor(), alpha);
    pbrMat->value().roughnessFactor = chronoMat->GetRoughness();
    pbrMat->value().metallicFactor = chronoMat->GetMetallic();
    pbrMat->value().diffuseFactor = vsg::vec4CHLinear(chronoMat->GetDiffuseColor(), alpha);
    pbrMat->value().alphaMask = alpha;
    pbrMat->value().alphaMaskCutoff = 0.3f;

    return pbrMat;
}

vsg::ref_ptr<vsg::vec4Array> createHapkeParametersFromChronoMaterial(const ChVisualMaterial& material) {
    const double w = material.GetHapkeW(), b = material.GetHapkeB(), c = material.GetHapkeC();
    const double amplitude = material.GetHapkeBs0(), width = std::max(material.GetHapkeHs(), 1e-4f);
    const double tan_theta = std::max(std::tan(material.GetHapkeRoughness()), 1e-3f);
    const double filled = 1.209 * std::pow(material.GetHapkePhi(), 2.0 / 3.0);
    const double porosity = filled > 1e-6 ? -std::log(1 - std::min(filled, 0.999)) / filled : 1.0;

    // The scale: what hapkeBrightness gives for light at 30 degrees seen from straight above, where the model is simpler,
    // is to be the brightness of a diffuse surface
    const double cos_i = std::sqrt(0.75), sin_i = 0.5, cos_g = cos_i, tan_half_g = sin_i / (1 + cos_i);
    const double chi = 1 / std::sqrt(1 + CH_PI * tan_theta * tan_theta), x = cos_i / (sin_i * tan_theta);
    const double mu0 = chi * (cos_i + sin_i * tan_theta * std::exp(-x * x / CH_PI) / (2 - std::exp(-2 * x / CH_PI))), mu = chi;
    const double seen = chi * cos_i / mu0;
    const double gamma = std::sqrt(1 - w), r0 = (1 - gamma) / (1 + gamma);
    auto multiple = [&](double cosine) {
        const double y = cosine / porosity;
        return 1 / (1 - w * y * (r0 + (0.5 - r0 * y) * std::log((1 + y) / y)));
    };
    auto lobe = [&](double cosine) { return (1 - b * b) * std::pow(1 - 2 * b * cosine + b * b, -1.5); };
    const double phase = 0.5 * ((1 + c) * lobe(cos_g) + (1 - c) * lobe(-cos_g)) * (1 + amplitude / (1 + tan_half_g / width));
    const double brightness = mu0 / (mu0 + mu) * (phase + multiple(mu0) * multiple(mu) - 1) * seen;
    const double scale = brightness > 0 ? cos_i / brightness : 0.0;

    return vsg::vec4Array::create({vsg::vec4(static_cast<float>(w), static_cast<float>(b), static_cast<float>(c), static_cast<float>(amplitude)),
                                   vsg::vec4(static_cast<float>(width), static_cast<float>(porosity), static_cast<float>(tan_theta), static_cast<float>(scale))});
}

vsg::ref_ptr<vsg::PhongMaterialValue> createPhongMaterialFromChronoMaterial(std::shared_ptr<chrono::ChVisualMaterial> chronoMat) {
    auto phongMat = vsg::PhongMaterialValue::create();
    float alpha = chronoMat->GetOpacity();

    // Chrono colors are authored in sRGB; the shader computes lighting in linear space
    phongMat->value().emissive = vsg::vec4CHLinear(chronoMat->GetEmissiveColor(), alpha);
    phongMat->value().specular = vsg::vec4CHLinear(chronoMat->GetSpecularColor(), alpha);
    phongMat->value().diffuse = vsg::vec4CHLinear(chronoMat->GetDiffuseColor(), alpha);
    phongMat->value().alphaMask = alpha;
    phongMat->value().alphaMaskCutoff = 0.3f;
    phongMat->value().ambient = vsg::vec4CHLinear(chronoMat->GetAmbientColor(), alpha);
    return phongMat;
}

}  // namespace vsg3d
}  // namespace chrono
