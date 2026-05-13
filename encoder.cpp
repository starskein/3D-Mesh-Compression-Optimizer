/* The copyright in this software is being made available under the BSD
 * Licence, included below.  This software may be subject to other third
 * party and contributor rights, including patent rights, and no such
 * rights are granted under this licence.
 *
 * Copyright (c) 2022, ISO/IEC
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright
 *   notice, this list of conditions and the following disclaimer.
 *
 * * Redistributions in binary form must reproduce the above copyright
 *   notice, this list of conditions and the following disclaimer in the
 *   documentation and/or other materials provided with the distribution.
 *
 * * Neither the name of the ISO/IEC nor the names of its contributors
 *   may be used to endorse or promote products derived from this
 *   software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include "encoder.hpp"

#include <cmath>

#include <array>
#include <cstdio>
#include <sstream>
#include <unordered_map>

#include <iostream>
#include <fstream>
#include <stdio.h>
#include <string.h>

#include <future>

#include "motionContexts.hpp"
#include "displacementContexts.hpp"
#include "entropy.hpp"
#include "vmc.hpp"
#include "metrics.hpp"
#include "geometryDecimate.hpp"
#include "textureParametrization.hpp"
#include "geometryParametrization.hpp"
#include "transferColor.hpp"
#include "util/misc.hpp"

#include "geometryEncoder.hpp"
#include "videoEncoder.hpp"
#include "colourConverter.hpp"

#include "util/mesh.hpp"

namespace vmesh {

//============================================================================
//construct refListStruct in BMSPS from input parameters, encParams.refFrameDiff
void
constructMspsRefListStruct(BaseMeshSequenceParameterSetRbsp& msps,
                           const VMCEncoderParameters&       encParams) {
  //refFrameDiff:1,2,3,4...
  size_t numRefList          = encParams.maxNumRefBmeshList;
  size_t numActiveRefEntries = encParams.maxNumRefBmeshFrame;
  for (size_t list = 0; list < numRefList; list++) {
    MeshRefListStruct refList;
    refList.setNumRefEntries(numActiveRefEntries);
    refList.allocate();
    for (size_t i = 0; i < refList.getNumRefEntries(); i++) {
      int mfocDiff = -1;
      if (i == 0)
        mfocDiff =
          encParams.refFrameDiff
            [0];  //the absolute difference between the foc values of current & ref
      else
        mfocDiff =
          encParams.refFrameDiff[i]
          - encParams.refFrameDiff
              [i
               - 1];  //the absolute difference between the foc values ref[i-1] & ref[i]
      refList.setAbsDeltaMfocSt(i, std::abs(mfocDiff));
      refList.setStrafEntrySignFlag(
        i, mfocDiff < 0 ? false : true);  //0.minus 1.plus
      refList.setStRefMeshFrameFlag(i, true);
    }
    msps.addBmeshRefListStruct(refList);
  }
}
//============================================================================
void
createMeshParameterSet(BaseMeshSequenceParameterSetRbsp& bmsps,
                       BaseMeshFrameParameterSetRbsp&    bmfps,
                       const VMCEncoderParameters&       params) {
  bmsps.setBmspsGeometry3dBitDepthMinus1(params.qpPosition - 1);
  bmsps.setBmspsIntraMeshCodecId(params.meshCodecId);
  //bmsps.setBmspsInterMeshCodecId(params.meshCodecId);
  if (params.motionVertexTraversal == "default")
    bmsps.setBmspsIntraMeshPostReindexMethod(0);
  else if (params.motionVertexTraversal == "degree")
    bmsps.setBmspsIntraMeshPostReindexMethod(1);
  if (params.iDeriveTextCoordFromPos == 0) {
    // basemesh will contain only one attribute: ATTR_TEXTCOORD
    bmsps.setBmspsMeshAttributeCount(1);
    bmsps.setBmspsMeshAttributeTypeId(MeshAttribueType::ATTRIBUTE_TEXTURE, 0);
    bmsps.setBmspsAttributeBitDepthMinus1(params.qpTexCoord - 1, 0);
  } else if (params.iDeriveTextCoordFromPos == 1) {
    // basemesh will contain only one attribute: ATTR_TEXTCOORD
    // orthoAtlas will use the UV to transmit the face IDs
    bmsps.setBmspsMeshAttributeCount(1);
    bmsps.setBmspsMeshAttributeTypeId(MeshAttribueType::ATTRIBUTE_TEXTURE, 0);
    bmsps.setBmspsAttributeBitDepthMinus1(0, 0);  // this should be adjusted???
  } else if (params.iDeriveTextCoordFromPos == 2) {
    // basemesh will contain only one attribute: ATTR_FACEGROUP
    bmsps.setBmspsMeshAttributeCount(1);
    bmsps.setBmspsMeshAttributeTypeId(MeshAttribueType::ATTRIBUTE_FACEGROUPID,
                                      0);
    bmsps.setBmspsAttributeBitDepthMinus1(0, 0);
  } else if (params.iDeriveTextCoordFromPos == 3) {
    // basemesh will not contain any attribute
    bmsps.setBmspsMeshAttributeCount(0);
  }

  constructMspsRefListStruct(bmsps, params);
  bmsps.setBmspsMotiongroupSize(params.motionGroupSize);
  bmsps.setMaxNumNeighborsMotion(params.maxNumNeighborsMotion);
  bmsps.setMaxNumMotionVectorPredictor(params.maxNumMotionVectorPredictor);
  bmfps.setBfpsMeshSequenceParameterSetId(
    (bmsps.getBmspsSequenceParameterSetId()));
  bmfps.getSubmeshInformation().setBmsiUseSingleMeshFlag(params.numSubmesh
                                                         == 1);
  bmfps.getSubmeshInformation().setBmsiNumSubmeshesMinus1(params.numSubmesh
                                                          - 1);
  if (bmfps.getSubmeshInformation().getBmsiSignalledSubmeshIdFlag()) {
    uint32_t v =
      (uint32_t)ceil(
        log2(bmfps.getSubmeshInformation().getBmsiNumSubmeshesMinus1() + 1))
      - 1;
    bmfps.getSubmeshInformation().setBmsiSignalledSubmeshIdLengthMinus1(v);
  } else {
    uint32_t v =
      (uint32_t)ceil(
        log2(bmfps.getSubmeshInformation().getBmsiNumSubmeshesMinus1() + 1))
      - 1;
    bmfps.getSubmeshInformation().setBmsiSignalledSubmeshIdLengthMinus1(v);
  }
}
int32_t
setV3CParameterSet(V3CParameterSet&            vps,
                   uint16_t                    atlasId,
                   uint32_t                    v3cParameterSetId,
                   const VMCEncoderParameters& params) {
  uint16_t frameWidth                    = 0;  //geometryWidth
  uint16_t frameHeight                   = 0;  //geometryHeight
  uint16_t avgFrameRate                  = 0;
  uint32_t mapCountMinus1                = 0;
  bool     multipleMapStreamsPresentFlag = 0;
  bool     auxiliaryVideoPresentFlag     = 0;
  bool     occupancyVideoPresentFlag     = 0;
  bool     geometryVideoPresentFlag      = params.encodeDisplacementType != 0;
  bool     attributeVideoPresentFlag     = params.encodeTextureVideo;

  //  vps.getMapAbsoluteCodingEnableFlag(0, 0) = true;
  //  vps.getMapPredictorIndexDiff(0, 0)       = false;

  vps.init(v3cParameterSetId,
           atlasId,
           frameWidth,
           frameHeight,
           avgFrameRate,
           mapCountMinus1,
           multipleMapStreamsPresentFlag,
           auxiliaryVideoPresentFlag,
           occupancyVideoPresentFlag,
           geometryVideoPresentFlag,
           attributeVideoPresentFlag);

  //======================================================================
  //profileTierLevel Codec GroupIdc : ISO/IEC 23090-5:2023(E) TableA-1
  //TODO: [profilecodec_idc]
  vps.getProfileTierLevel().setProfileCodecGroupIdc(
    params.profileCodecGroupId);
  if (params.encodeDisplacementType == 1)  //displacement codec
  {
    std::cout << "!!PROFILE GROUP IDC IS SET as AC_CODED(" << (int)AC_CODED
              << ")  (GVD: AC coded AVD: HEVC Main10\n";
    vps.getProfileTierLevel().setProfileCodecGroupIdc(AC_CODED);
  }
  // Geometry information
  auto& gi                         = vps.getGeometryInformation(0);
  gi.getGeometry2dBitdepthMinus1() = params.geometryVideoBitDepth - 1;
  gi.setGeometry3dCoordinatesBitdepthMinus1(params.bitDepthPosition - 1);
  if (vps.getProfileTierLevel().getProfileCodecGroupIdc() == 127)
    gi.getGeometryCodecId() = params.geometryCodecId;
  else gi.getGeometryCodecId() = 0;
  //vps.getGeometryInformation(atlasId).getGeometry3dCoordinatesBitdepthMinus1()+1;
  // Attribute information
  auto& ai = vps.getAttributeInformation(0);
  if (params.encodeTextureVideo) {
    ai.allocate(1);
    //TODO: textureVideoBitDepth : it should be InputBitDepth(8 bits for PNG inputs), videoBitdepth is for video codec(10bits) (issue120)
    ai.getAttribute2dBitdepthMinus1(0) = params.textureInputBitDepth - 1;
    if (vps.getProfileTierLevel().getProfileCodecGroupIdc() == 127)
      ai.getAttributeCodecId(0) = params.textureCodecId;
    else ai.getAttributeCodecId(0) = 0;
  }

  vps.setExtensionPresentFlag(true);
  vps.setExtensionCount(1);

  vps.setExtensionType(0, (uint8_t)VPS_EXT_VDMC);
  auto& vmcExt = vps.getVpsVdmcExtension();
  vmcExt.setAtlasCount(1);
  //vmcExt.setVpsExtMeshDataSubstreamCodecId(0, atlasId); TODO: not being used in the RefSW now? Should we indicate MEB here?
  vmcExt.setVpsExtMeshGeo3dBitdepthMinus1(params.bitDepthPosition - 1,
                                          atlasId);
  //vmcExt.setVpsExtMeshGeo3dMSBAlignFlag(false, atlasId);
  if (params.iDeriveTextCoordFromPos == 0) {
    // basemesh contains a single ATTR_TEXTCOORD
    vmcExt.setVpsExtMeshDataAttributeCount(1, atlasId);
    int attrIdx = 0;
    vmcExt.setVpsExtMeshAttributeBitdepthMinus1(
      params.bitDepthTexCoord - 1, atlasId, attrIdx);
    vmcExt.setVpsExtMeshAttributeType(
      BASEMESH_ATTRIBUTE_TEXTURE, atlasId, attrIdx);
  } else if (params.iDeriveTextCoordFromPos == 1) {
    // basemesh contains a single ATTR_TEXTCOORD
    vmcExt.setVpsExtMeshDataAttributeCount(1, atlasId);
    int attrIdx = 0;
    vmcExt.setVpsExtMeshAttributeBitdepthMinus1(0, atlasId, attrIdx);
    vmcExt.setVpsExtMeshAttributeType(
      BASEMESH_ATTRIBUTE_TEXTURE, atlasId, attrIdx);
  } else if (params.iDeriveTextCoordFromPos == 2) {
    // basemesh contains a single ATTR_FACEGROUP_ID
    vmcExt.setVpsExtMeshDataAttributeCount(1, atlasId);
    int attrIdx = 0;
    vmcExt.setVpsExtMeshAttributeBitdepthMinus1(0, atlasId, attrIdx);
    vmcExt.setVpsExtMeshAttributeType(
      BASEMESH_ATTRIBUTE_FACEGROUPID, atlasId, attrIdx);
  } else if (params.iDeriveTextCoordFromPos == 3) {
    // basemesh does not contain any attribute
    vmcExt.setVpsExtMeshDataAttributeCount(0, atlasId);
  }
  for (size_t i = 0; i < vmcExt.getVpsExtMeshDataAttributeCount(atlasId);
       i++) {
    vmcExt.setVpsExtMeshAttributeBitdepthMinus1(
      params.bitDepthTexCoord - 1, atlasId, i);
  }
  //NOTE: this can be updated later in updateParameterSets()
  vmcExt.allocateAttributeFramesize(
    vps.getAttributeInformation(atlasId).getAttributeCount(), atlasId);
  for (size_t i = 0;
       i < vps.getAttributeInformation(atlasId).getAttributeCount();
       i++) {
    vmcExt.setVpsExtAttributeFrameWidth(params.textureWidth, atlasId, i);
    vmcExt.setVpsExtAttributeFrameHeight(params.textureHeight, atlasId, i);
  }
  return 0;
}
//============================================================================

int32_t
VMCEncoder::initializeParameterSets(V3cBitstream&               syntax,
                                    V3CParameterSet&            vps,
                                    int32_t                     gofIndex,
                                    int32_t                     frameCount,
                                    const VMCEncoderParameters& params) {
  uint8_t       atlasId = 0;
  const uint8_t aspsId  = 0;
  const uint8_t afpsId  = 0;
  const uint8_t bmspsId = 0;
  const uint8_t bmfpsId = 0;

  // Allocate VPS, Atlas and base mesh
  //syntax.allocateAtlas(1);
  //syntax.allocateBaseMesh(1);
  syntax.getActiveVpsId() = gofIndex;
  syntax.getAtlasId()     = atlasId;
  syntax.setDisplacementCodecType(params.encodeDisplacementType == 1 ? 1 : 0);
  // V3C parameter set
  setV3CParameterSet(
    vps, syntax.getAtlasId(), syntax.getActiveVpsId(), params);

  // Atlas Data Substream
  auto& adStream = syntax.getAtlasDataStream();
  adStream.setAtlasId(syntax.getAtlasId());
  adStream.setV3CParameterSetId(syntax.getActiveVpsId());
  // Atlas sequence parameter set
  auto& asps = adStream.addAtlasSequenceParameterSet();
  asps.setFrameWidth(0);
  asps.setFrameHeight(0);
  asps.getGeometry3dBitdepthMinus1()  = params.bitDepthPosition - 1;
  asps.getGeometry2dBitdepthMinus1()  = params.bitDepthTexCoord - 1;
  asps.getLog2PatchPackingBlockSize() = params.log2GeometryVideoBlockSize;
  asps.getExtensionFlag()             = 1;
  asps.getVdmcExtensionFlag()         = 1;

  // ASPS extension
  auto& ext = asps.getAsveExtension();
  ext.setAsveSubdivisionMethod(
    uint32_t(params.intraGeoParams.subdivisionMethod));
  ext.setAsveSubdivisionIterationCount(
    uint32_t(params.liftingSubdivisionIterationCount));
  ext.setAsveTransformMethod((uint8_t)TransformMethod::LINEAR_LIFTING);
  ext.setAsveDisplacementCoordinateSystem(
    (bool)params.displacementCoordinateSystem);
  if (params.encodeTextureVideo) ext.setAsveNumAttributeVideo(1);
  else ext.setAsveNumAttributeVideo(0);

  auto& ltp = ext.getAspsExtLtpDisplacement();
  ltp.setNumLod(ext.getAsveSubdivisionIterationCount() + 1);
  ltp.setVdmcTransformLodQuantizationFlag(
    params.lodDisplacementQuantizationFlag);
  ltp.setVdmcAdaptiveQuantizationEnabledFlag(
    params.displacementQuantizationType
    == DisplacementQuantizationType::ADAPTIVE);
  ltp.setVdmcTransformLiftingQuantizationParameters(
    0, params.liftingQP[0]);  //{16, 28, 28};
  ltp.setVdmcTransformLiftingQuantizationParameters(1, params.liftingQP[1]);
  ltp.setVdmcTransformLiftingQuantizationParameters(2, params.liftingQP[2]);
  ltp.setVdmcBitDepthOffset(params.bitDepthOffset);

  for (int LoDIdx = 0; LoDIdx < ext.getAsveSubdivisionIterationCount();
       LoDIdx++) {
    uint8_t numComp = 3;
    ltp.allocComponents(numComp, LoDIdx);
    for (int compIdx = 0; compIdx < numComp; compIdx++) {
      int8_t value =
        params.liftingQuantizationParametersPerLevelOfDetails[LoDIdx][compIdx]
        - ext.getAsveDisplacementQPMinusN();
      ltp.setVdmcTransformLodDeltaQP(LoDIdx, compIdx, std::abs(value));
      ltp.setVdmcTransformLodDeltaQPSign(LoDIdx, compIdx, (value < 0) ? 1 : 0);
    }
  }

  ltp.setVdmcTransformLog2LiftingLodInverseScale(
    0, params.liftingLevelOfDetailInverseScale[0]);  //{2, 2, 2};
  ltp.setVdmcTransformLog2LiftingLodInverseScale(
    1, params.liftingLevelOfDetailInverseScale[1]);
  ltp.setVdmcTransformLog2LiftingLodInverseScale(
    2, params.liftingLevelOfDetailInverseScale[2]);

  //  ltp.setVdmcTransformLiftingSkipUpdateFlag();
  ltp.setVdmcTransformLog2LiftingUpdateWeight(
    params.liftingLog2UpdateWeight);  //-8 -> 0.125;
  ltp.setVdmcTransformLog2LiftingPredictionWeight(
    params.liftingLog2PredictionWeight);  //= -1->0.5;
  ltp.setVdmcTransformLiftingAdaptiveUpdateWeightFlag(
    params.liftingAdaptiveUpdateWeightFlag);
  if (ltp.getVdmcTransformLiftingAdaptiveUpdateWeightFlag()) {
    ltp.setVdmcTransformLiftingUpdateWeightNumerator(
      0, params.liftingUpdateWeightNumerator[0]);  //{1, 1, 1};
    ltp.setVdmcTransformLiftingUpdateWeightNumerator(
      1, params.liftingUpdateWeightNumerator[1]);
    ltp.setVdmcTransformLiftingUpdateWeightNumerator(
      2, params.liftingUpdateWeightNumerator[2]);

    ltp.setVdmcTransformLiftingUpdateWeightDenominator(
      0, params.liftingUpdateWeightDenominator[0]);  //{4, 8, 16};
    ltp.setVdmcTransformLiftingUpdateWeightDenominator(
      1, params.liftingUpdateWeightDenominator[1]);
    ltp.setVdmcTransformLiftingUpdateWeightDenominator(
      2, params.liftingUpdateWeightDenominator[2]);
  }

  //bugfixB
  ext.getDisplacement1D()             = params.applyOneDimensionalDisplacement;
  ext.getDisplacementReversePacking() = params.displacementReversePacking;

  // orthoAtlas parameters
  ext.getProjectionTextCoordEnableFlag() =
    (params.iDeriveTextCoordFromPos >= 1);
  if (ext.getProjectionTextCoordEnableFlag()) {
    ext.getProjectionTextCoordMappingMethod() =
      params.iDeriveTextCoordFromPos - 1;
    ext.getProjectionTextCoordScaleFactor() = params.packingScaling;
  }

  // Atlas frame parameter set
  auto& afps                            = adStream.addAtlasFrameParameterSet();
  afps.getAtlasSequenceParameterSetId() = aspsId;
  afps.getAtlasFrameParameterSetId()    = afpsId;
  afps.getExtensionFlag()               = true;
  afps.getVmcExtensionFlag()            = true;
  auto& afpsVdmcExt                     = afps.getAfveExtension();
  auto& meshInfo = afpsVdmcExt.getAtlasFrameMeshInformation();
  if (params.numSubmesh == 1) {
    meshInfo.getSingleMeshInAtlasFrameFlag() = true;
  } else {
    meshInfo.getNumSubmeshesInAtlasFrameMinus1() = params.numSubmesh - 1;
    meshInfo.getSingleMeshInAtlasFrameFlag()     = false;
    meshInfo.getSignalledSubmeshIdFlag()         = false;
  }
  afpsVdmcExt.setAfveOverridenFlag(false);
  if (ext.getProjectionTextCoordEnableFlag()) {
    for (int i = 0; i < meshInfo.getNumSubmeshesInAtlasFrameMinus1() + 1;
         i++) {
      afpsVdmcExt.getProjectionTextcoordPresentFlag(i) = true;
      if (afpsVdmcExt.getProjectionTextcoordPresentFlag(i)) {
        //afpsVdmcExt.getProjectionTextcoordWidth(i) = params.texParamWidth;
        //afpsVdmcExt.getProjectionTextcoordHeight(i) = params.texParamHeight;
        afpsVdmcExt.getProjectionTextcoordWidth(i) =
          params.texturePackingWidth;
        afpsVdmcExt.getProjectionTextcoordHeight(i) =
          params.texturePackingHeight;

        afpsVdmcExt.getProjectionTextcoordGutter(i) = params.gutter;
      }
    }
  }

  // Atlas frame tile information
  auto& afti                           = afps.getAtlasFrameTileInformation();
  afti.getSingleTileInAtlasFrameFlag() = true;
  afti.getSignalledTileIdFlag()        = false;

  // Atlas tile layer
  //NOTE: One atlas tile can have multiple patch data units that corresponding to submeshes
  for (size_t i = 0; i < frameCount; i++) {
    auto& atl = adStream.addAtlasTileLayer();
    auto& ath = atl.getHeader();
    ath.setFrameIndex(i);
    ath.setAtlasFrmOrderCntVal(i);
    ath.setAtlasFrmOrderCntLsb(i);
    ath.getAtlasFrameParameterSetId()    = afpsId;
    ath.getNumRefIdxActiveOverrideFlag() = false;
    ath.getRefAtlasFrameListSpsFlag()    = false;
    ath.getRefAtlasFrameListIdx()        = 0;
    ath.getId()                          = 0;
    ath.setType(I_TILE);

    for (int32_t j = 0; j < params.numSubmesh; j++) {
      atl.getDataUnit().addPatchInformationData(I_INTRA);
    }
    // init ref list;
    auto& refList              = ath.getRefListStruct();
    refList.getNumRefEntries() = 0;
    refList.allocate();
    for (size_t j = 0; j < refList.getNumRefEntries(); j++) {
      int32_t afocDiff                  = j == 0 ? -1 : 1;
      refList.getAbsDeltaAfocSt(j)      = std::abs(afocDiff);
      refList.getStrafEntrySignFlag(j)  = afocDiff < 0 ? false : true;
      refList.getStRefAtlasFrameFlag(j) = true;
    }
  }

  // Mesh sub bitstream
  auto& baseMesh = syntax.getBaseMeshDataStream();
  baseMesh.setAtlasId(syntax.getAtlasId());
  baseMesh.setV3CParameterSetId(syntax.getActiveVpsId());

  // Base mesh sequence parameter set
  auto& bmsps = baseMesh.addBaseMeshSequenceParameterSet(bmspsId);
  auto& bmfps = baseMesh.addBaseMeshFrameParameterSet(bmfpsId);
  createMeshParameterSet(bmsps, bmfps, params);

  // allocate structures
  initialize(params.numSubmesh, frameCount, 0, params);
  return 0;
}
//
void
VMCEncoder::setFilePaths(std::vector<std::string>& inputSubmeshPaths,
                         std::string               inputMeshPath,
                         std::string               inputTexturePath,
                         std::string               reconstructMeshPath,
                         std::string               reconstructTexturePath,
                         std::string reconstructedMaterialLibPath,
                         int32_t     startFrame) {
  inputSubmeshPaths_            = inputSubmeshPaths;
  inputMeshPath_                = inputMeshPath;
  inputTexturePath_             = inputTexturePath;
  reconstructedMeshPath_        = reconstructMeshPath;
  reconstructedTexturePath_     = reconstructTexturePath;
  reconstructedMaterialLibPath_ = reconstructedMaterialLibPath;
  startFrame_                   = startFrame;
}
//============================================================================

void
VMCEncoder::unifyVertices(const VMCGroupOfFramesInfo& gofInfo,
                          std::vector<VMCSubmesh>&    gof,
                          const VMCEncoderParameters& params) {
  const auto                        startFrame = gofInfo.startFrameIndex_;
  const auto                        frameCount = gofInfo.frameCount_;
  const auto                        lastFrame  = startFrame + frameCount - 1;
  std::vector<std::vector<int32_t>> umappings(frameCount);
  for (int f = startFrame; f <= lastFrame; ++f) {
    const auto findex = f - startFrame;
    auto&      frame  = gof[findex];
    frame.base.resizeNormals(0);
    frame.base.resizeNormalTriangles(0);
    frame.subdiv.resizeNormals(0);
    frame.subdiv.resizeNormalTriangles(0);
    frame.reference.clear();
    frame.mapped.clear();
    frame.decimateTexture.clear();
    if (params.unifyVertices && params.liftingSubdivisionIterationCount == 0) {
      auto& base   = frame.base;
      auto& subdiv = frame.subdiv;
      assert(base.pointCount() == subdiv.pointCount());
      assert(base.triangleCount() == subdiv.triangleCount());
      assert(base.texCoordCount() == subdiv.texCoordCount());
      assert(base.texCoordTriangleCount() == subdiv.texCoordTriangleCount());
      std::vector<Vec3<MeshType>> upoints;
      std::vector<Triangle>       utriangles;
      const auto                  pointCount0 = base.pointCount();
      const auto&                 frameInfo   = gofInfo.frameInfo(findex);
      auto&                       umapping    = umappings[findex];
      if (frameInfo.type == I_BASEMESH) {
        printf("Frame %2d: INTRA \n", findex);
        UnifyVertices(
          base.points(), base.triangles(), upoints, utriangles, umapping);
        std::swap(base.points(), upoints);
        std::swap(base.triangles(), utriangles);
        RemoveDegeneratedTriangles(base);
        const auto pointCount1 = base.pointCount();
        assert(pointCount1 <= pointCount0);
        upoints.resize(pointCount1);
        for (int32_t vindex = 0; vindex < pointCount0; ++vindex) {
          upoints[umapping[vindex]] = subdiv.point(vindex);
        }
        std::swap(subdiv.points(), upoints);
        subdiv.triangles()         = base.triangles();
        subdiv.texCoordTriangles() = base.texCoordTriangles();
      } else {
        printf("Frame %2d: INTER: Index = %2d ref = %2d Previous = %2d \n",
               findex,
               frameInfo.frameIndex,
               frameInfo.referenceFrameIndex,
               frameInfo.previousFrameIndex);
        umapping             = umappings[frameInfo.previousFrameIndex];
        const auto& refFrame = gof[frameInfo.previousFrameIndex];
        upoints              = base.points();
        base                 = refFrame.base;
        for (int32_t vindex = 0; vindex < pointCount0; ++vindex) {
          base.setPoint(umapping[vindex], upoints[vindex]);
        }
        upoints = subdiv.points();
        subdiv  = refFrame.subdiv;
        for (int32_t vindex = 0; vindex < pointCount0; ++vindex) {
          subdiv.setPoint(umapping[vindex], upoints[vindex]);
        }
      }
      // Save intermediate files
      if (params.keepBaseMesh) {
        const auto prefix =
          _keepFilesPathPrefix + "fr_" + std::to_string(findex);
        frame.base.save(prefix + "_base_uni.ply");
        frame.subdiv.save(prefix + "_subdiv_uni.ply");
      }
    }
  }
}

//============================================================================
template<typename T>  //Frame<uint16_t>& image -> Frame<T>&image
void
VMCEncoder::convertTextureImage(Frame<T>&          image,
                                int32_t            frameIndex,
                                vmesh::ColourSpace inputColorFormat,
                                int32_t            inputBitdepth,
                                vmesh::ColourSpace outputColorFormat,
                                int32_t            outputBitdepth,
                                int32_t            textureVideoUpsampleFilter,
                                bool               textureVideoFullRange) {
  // convert BGR444 8bits to BGR444 10bits
  if (inputColorFormat != outputColorFormat) {  // convert BGR444 to YUV420
#if USE_HDRTOOLS
    auto convert = ColourConverter<uint16_t>::create(1);
    convert->initialize(params.textureVideoHDRToolEncConfig);
#else
    auto convert = ColourConverter<uint16_t>::create(0);
    auto mode = toString(inputColorFormat) + "_" + toString(outputColorFormat)
                + "_" + std::to_string(inputBitdepth) + "_"
                + std::to_string(outputBitdepth)
                + "_"
                //"YUV420p_BGR444p_10_8_"
                + std::to_string(textureVideoUpsampleFilter) + "_"
                + std::to_string(textureVideoFullRange);
    std::cout << "convert mode: " << mode << "\n";
    convert->initialize(mode);
#endif
    convert->convert(image);
  }
}
void
VMCEncoder::setVideoCodecConfig(const VMCEncoderParameters& encParams) {
  if (encParams.textureBGR444)
    videoAttributeColourSpace_ = vmesh::ColourSpace::BGR444p;
  sourceAttributeBitdetph_ = encParams.textureInputBitDepth;
  videoAttributeBitdetph_  = encParams.textureVideoBitDepth;

  vmesh::ColourSpace sourceGeometryColourSpace_;
  vmesh::ColourSpace videoGeometryColourSpace_;
}
//*************//
//a texture map corresponding to a submesh is placed on a prefixed location
//#submesh=1,3,4 & 31 are defined here
void
VMCEncoder::setSubtextureVideoSize(const VMCEncoderParameters& encParams,
                                   int32_t                     submeshCount) {
  subTextureVideoSize.resize(submeshCount);
  subTextureVideoTL.resize(submeshCount);
  for (int32_t submeshIdx = 0; submeshIdx < submeshCount; submeshIdx++) {
    subTextureVideoSize[submeshIdx] = std::pair<int32_t, int32_t>(
      encParams.textureWidth, encParams.textureHeight);
    subTextureVideoTL[submeshIdx] = std::pair<int32_t, int32_t>(0, 0);
  }  //submeshIdx
  if (submeshCount == 1) return;
  if (!encParams.encodeTextureVideo) return;

  if (submeshCount == 2) {
    subTextureVideoSize[0] = std::pair<int32_t, int32_t>(
      encParams.textureWidth / 2, encParams.textureHeight);
    subTextureVideoSize[1] = std::pair<int32_t, int32_t>(
      encParams.textureWidth / 2, encParams.textureHeight);

    subTextureVideoTL[1] =
      std::pair<int32_t, int32_t>(encParams.textureWidth / 2, 0);
  } else if (submeshCount == 3) {
    subTextureVideoSize[0] = std::pair<int32_t, int32_t>(
      encParams.textureWidth / 2, encParams.textureHeight / 2);
    subTextureVideoSize[1] = std::pair<int32_t, int32_t>(
      encParams.textureWidth / 2, encParams.textureHeight);
    subTextureVideoSize[2] = std::pair<int32_t, int32_t>(
      encParams.textureWidth / 2, encParams.textureHeight / 2);

    subTextureVideoTL[1] =
      std::pair<int32_t, int32_t>(encParams.textureWidth / 2, 0);
    subTextureVideoTL[2] =
      std::pair<int32_t, int32_t>(0, encParams.textureHeight / 2);
  } else if (submeshCount == 4) {
    auto subTextureWidth  = encParams.textureWidth / 2;
    auto subTextureHeight = encParams.textureHeight / 2;
    for (int si = 0; si < submeshCount; si++) {
      subTextureVideoSize[si] =
        std::pair<int32_t, int32_t>(subTextureWidth, subTextureHeight);
    }
    for (int si = 0; si < submeshCount; si++) {
      subTextureVideoTL[si].first  = (si % 2) * subTextureWidth;   //x
      subTextureVideoTL[si].second = (si / 2) * subTextureHeight;  //y
    }
  } else if (submeshCount == 31) {
    auto subTextureWidth  = encParams.textureWidth / 4;
    auto subTextureHeight = encParams.textureHeight / 8;
    for (int si = 0; si < submeshCount - 1; si++) {
      subTextureVideoSize[si] =
        std::pair<int32_t, int32_t>(subTextureWidth, subTextureHeight);
    }
    subTextureVideoSize[submeshCount - 1] =
      std::pair<int32_t, int32_t>(subTextureWidth * 2, subTextureHeight);

    for (int si = 0; si < submeshCount; si++) {
      subTextureVideoTL[si].first  = (si % 4) * subTextureWidth;   //x
      subTextureVideoTL[si].second = (si / 4) * subTextureHeight;  //y
    }
  }
}

//============================================================================
bool
VMCEncoder::compressDisplacementsVideo(FrameSequence<uint16_t>& dispVideo,
                                       FrameSequence<uint16_t>& dispVideoRec,
                                       VideoBitstream&          videoStream,
                                       int32_t                  frameCount,
                                       const VMCEncoderParameters& params) {
  //Encode
  if (params.keepVideoFiles) {
    auto prefix = _keepFilesPathPrefix + "disp";
    dispVideo.save(
      dispVideo.createName(prefix + "_enc", params.geometryVideoBitDepth));
  }
  VideoEncoderParameters videoEncoderParams;
  videoEncoderParams.encoderConfig_    = params.geometryVideoEncoderConfig;
  videoEncoderParams.inputBitDepth_    = params.geometryVideoBitDepth;
  videoEncoderParams.internalBitDepth_ = params.geometryVideoBitDepth;
  //videoEncoderParams.outputBitDepth_   = videoEncoderParams.inputBitDepth_;
  videoEncoderParams.qp_        = (params.displacementQuantizationType
                            == DisplacementQuantizationType::ADAPTIVE)
                                    ? -(params.geoVideoQP[0] - 8)
                                    : +8;
  videoEncoderParams.usePccRDO_ = false;
  if (params.displacementVideoChromaFormat != 1)
    videoEncoderParams.profile_ = "main-RExt";
  FrameSequence<uint16_t>& rec            = dispVideoRec;
  std::vector<uint8_t>&    videoBitstream = videoStream.vector();
  printf("*********************************************************\n");
  printf("geometryVideoEncoderId = %d (%s) CodeGroup Idc: %s \n",
         (int)params.geometryVideoEncoderId,
         toString(params.geometryVideoEncoderId).c_str(),
         (params.profileCodecGroupId != VideoCodecGroupId::MP4RA
            ? toString(params.profileCodecGroupId).c_str()
            : toString(params.geometryCodecId).c_str()));
  fflush(stdout);
  //TODO: [profilecodec_idc] the config should contain the profile indicated by profileCodecGroupId(or geometryCodecId if profileCodecGroupId=127) such as HEVCMAIN10 etc not only encoder s/w(HM, FFMPEG etc)
  auto encoder = VideoEncoder<uint16_t>::create(params.geometryVideoEncoderId);
  encoder->encode(dispVideo, videoEncoderParams, videoBitstream, rec);

  // Save intermediate files
  if (params.keepVideoFiles) {
    auto prefix = _keepFilesPathPrefix + "disp";
    rec.save(rec.createName(prefix + "_rec", params.geometryVideoBitDepth));
    save(prefix + ".h265", videoBitstream);
  }
  return true;
}

void
VMCEncoder::textureBackgroundFilling(Frame<uint16_t>&            inTexture,
                                     Plane<uint8_t>&             occupancy,
                                     const VMCEncoderParameters& params) {
  Frame<uint8_t> reconstructedTexture(
    inTexture.width(), inTexture.height(), inTexture.colourSpace());
  reconstructedTexture = inTexture;

  if (params.textureTransferPaddingDilateIterationCount != 0) {
    Frame<uint8_t> tmpTexture;
    Plane<uint8_t> tmpOccupancy;
    for (int32_t it = 0;
         it < params.textureTransferPaddingDilateIterationCount;
         ++it) {
      DilatePadding(reconstructedTexture, occupancy, tmpTexture, tmpOccupancy);
      DilatePadding(tmpTexture, tmpOccupancy, reconstructedTexture, occupancy);
    }
  }
  if (params.textureTransferPaddingMethod == PaddingMethod::PUSH_PULL) {
    PullPushPadding(reconstructedTexture, occupancy);
  } else if (params.textureTransferPaddingMethod
             == PaddingMethod::SPARSE_LINEAR) {
    PullPushPadding(reconstructedTexture, occupancy);
    SparseLinearPadding(reconstructedTexture,
                        occupancy,
                        params.textureTransferPaddingSparseLinearThreshold);
  } else if (params.textureTransferPaddingMethod
             == PaddingMethod::SMOOTHED_PUSH_PULL) {
    SmoothedPushPull(reconstructedTexture, occupancy);
  } else if (params.textureTransferPaddingMethod
             == PaddingMethod::HARMONIC_FILL) {
    HarmonicBackgroundFill(reconstructedTexture, occupancy);
  }

  inTexture = reconstructedTexture;
}

//----------------------------------------------------------------------------

bool
VMCEncoder::compressTextureVideo(
  VideoBitstream&             videoStream,
  FrameSequence<uint16_t>&    videoSrcSequence,  //= reconTextures16bits;
  Sequence&                   reconstruct,
  int32_t                     frameOffset,
  const VMCEncoderParameters& params) {
  printf("Compress texture video \n");
  fflush(stdout);
  const auto width      = params.textureWidth;
  const auto height     = params.textureHeight;
  const auto frameCount = videoSrcSequence.frameCount();

  if (params.encodeTextureVideo) {
    videoSrcSequence.setSequenceInfo(
      params.textureWidth, params.textureHeight, videoAttributeColourSpace_);
    // Save intermediate files
    if (params.keepVideoFiles) {
      videoSrcSequence.save(videoSrcSequence.createName(
        _keepFilesPathPrefix + "tex_enc", videoAttributeBitdetph_));
    }
    if (params.checksum) {
      Checksum checksumRec;
      std::cout
        << "**********************************************************\n";
      std::string eString =
        "frame " + std::to_string(0) + "\tTextureConverted ";
      checksumRec.print(videoSrcSequence[0], eString);
      std::cout
        << "**********************************************************\n";
    }
    //Encode
    VideoEncoderParameters videoEncoderParams;
    videoEncoderParams.encoderConfig_    = params.textureVideoEncoderConfig;
    videoEncoderParams.inputBitDepth_    = videoAttributeBitdetph_;
    videoEncoderParams.internalBitDepth_ = videoAttributeBitdetph_;
    //    videoEncoderParams.outputBitDepth_   = videoEncoderParams.inputBitDepth_;
    videoEncoderParams.qp_ = params.textureVideoQP;
    if (params.useOccMapRDO) {
      videoEncoderParams.usePccRDO_        = true;
      videoEncoderParams.occupancyMapFile_ = params.occMapFilename;
    }
    printf("textureVideoEncoderId = %d (%s) CodeGroup Idc: %s \n",
           (int)params.textureVideoEncoderId,
           toString(params.textureVideoEncoderId).c_str(),
           (params.profileCodecGroupId != VideoCodecGroupId::MP4RA
              ? toString(params.profileCodecGroupId).c_str()
              : toString(params.textureCodecId).c_str()));
    fflush(stdout);
    FrameSequence<uint16_t> rec;
    std::vector<uint8_t>&   videoBitstream = videoStream.vector();
    auto                    encoder =
      VideoEncoder<uint16_t>::create(params.textureVideoEncoderId);
    encoder->encode(videoSrcSequence, videoEncoderParams, videoBitstream, rec);

    videoSrcSequence.clear();
    printf("encode texture video done \n");
    fflush(stdout);

    // Save intermediate files
    if (params.keepVideoFiles) {
      rec.save(rec.createName(_keepFilesPathPrefix + "tex_rec",
                              videoAttributeBitdetph_));
      save(_keepFilesPathPrefix + ".h265", videoBitstream);
    }
    //    reconstruct.textures() = rec;
    // Convert Rec YUV420 to BGR444
    for (int frameIdx = 0; frameIdx < frameCount; frameIdx++) {
      convertTextureImage(rec.frame(frameIdx),
                          frameIdx,
                          videoAttributeColourSpace_,
                          videoAttributeBitdetph_,
                          sourceAttributeColourSpace_,
                          sourceAttributeBitdetph_,
                          params.textureVideoUpsampleFilter,
                          params.textureVideoFullRange);

      //NOTE: texture needs to be Frame<uint8_t> for checksum, the pixel values of rec.frame are already in 8bits.
      reconstruct.texture(frameIdx) = rec.frame(frameIdx);
      reconstruct.texture(frameIdx).setColorSpace(
        rec.frame(frameIdx).colourSpace());
      encChecksum_.add(reconstruct.texture(frameIdx));
      if (!reconstructedTexturePath_.empty()) {
        char fnameEncTexture[1024];
        snprintf(fnameEncTexture,
                 1024,
                 reconstructedTexturePath_.c_str(),
                 frameIdx + frameOffset + startFrame_);
        reconstruct.texture(frameIdx).save(fnameEncTexture);
      }
    }  //frame

    rec.clear();
  }  //else
  return true;
}

//----------------------------------------------------------------------------

bool
VMCEncoder::computeDracoMapping(TriangleMesh<MeshType>      base,
                                std::vector<int32_t>&       mapping,
                                const int32_t               frameIndex,
                                const VMCEncoderParameters& params) const {
  // Save intermediate files
  if (params.keepBaseMesh) {
    base.save(_keepFilesPathPrefix + "fr_" + std::to_string(frameIndex)
              + "_mapping_src.ply");
  }
  // Scale
  const auto scalePosition = 1 << (18 - params.bitDepthPosition);
  const auto scaleTexCoord = 1 << 18;
  for (int32_t v = 0, vcount = base.pointCount(); v < vcount; ++v) {
    base.setPoint(v, (1 << 18) + Round(base.point(v) * scalePosition));
  }
  for (int32_t tc = 0, tccount = base.texCoordCount(); tc < tccount; ++tc) {
    base.setTexCoord(tc, Round(base.texCoord(tc) * scaleTexCoord));
  }
  // Save intermediate files
  if (params.keepBaseMesh) {
    base.save(_keepFilesPathPrefix + "fr_" + std::to_string(frameIndex)
              + "_mapping_scale.ply");
  }

  // Encode
  GeometryEncoderParameters encoderParams;
  // remove this one ??
  encoderParams.cl_ = 10;  // this is the default for draco
  //  were not specified before, using scale, extend to 20bits as base values may extend beyond the original scale
  encoderParams.qp_ = 20;
  // in practice 19 bits are used for texcoords as 1.0 is scaled as 0x4000
  // this only has incidence when qp-bits packing is used in the encoder
  encoderParams.qt_ = 19;
  // end remove those
  encoderParams.dracoUsePosition_  = params.dracoUsePosition;
  encoderParams.dracoUseUV_        = params.dracoUseUV;
  encoderParams.dracoMeshLossless_ = params.dracoMeshLossless;
  encoderParams.predCoder_         = params.predCoder;
  encoderParams.topoCoder_         = params.topoCoder;
  encoderParams.traversal_         = params.baseMeshVertexTraversal;
  encoderParams.reindexOutput_     = params.motionVertexTraversal;
  encoderParams.baseMeshDeduplicatePositions_ =
    params.baseMeshDeduplicatePositions;
  encoderParams.verbose = false;

  TriangleMesh<MeshType> rec;
  std::vector<uint8_t>   geometryBitstream;
  auto encoder = GeometryEncoder<MeshType>::create(params.meshCodecId);
  printf("DracoMapping: use_position = %d use_uv = %d mesh_lossless = %d \n",
         encoderParams.dracoUsePosition_,
         encoderParams.dracoUseUV_,
         encoderParams.dracoMeshLossless_);
  encoder->encode(base, encoderParams, geometryBitstream, rec);

  // Save intermediate files
  if (params.keepBaseMesh) {
    auto prefix =
      _keepFilesPathPrefix + "fr_" + std::to_string(frameIndex) + "_mapping";
    base.save(prefix + "_enc.ply");
    rec.save(prefix + "_rec.ply");
    save(prefix + ".drc", geometryBitstream);
  }

  // Geometry parametrisation base
  auto fsubdiv0 = base;
  fsubdiv0.subdivideMidPoint(params.liftingSubdivisionIterationCount);
  if (params.keepBaseMesh) {
    fsubdiv0.save(_keepFilesPathPrefix + "fr_" + std::to_string(frameIndex)
                  + "_mapping_fsubdiv0.ply");
  }
  std::vector<int32_t> texCoordToPoint0;
  if (fsubdiv0.texCoordCount() > 0)
    fsubdiv0.computeTexCoordToPointMapping(texCoordToPoint0);
  struct ArrayHasher {
    std::size_t operator()(const std::array<double, 5>& a) const {
      std::size_t h = 0;
      for (auto e : a) {
        h ^= std::hash<double>{}(e) + 0x9e3779b9 + (h << 6) + (h >> 2);
      }
      return h;
    }
  };
  std::map<std::array<double, 5>, int32_t> map0;
  const auto texCoordCount0 = fsubdiv0.texCoordCount();
  const auto coordCount0    = fsubdiv0.pointCount();
  int32_t    vCount = texCoordCount0 > 0 ? texCoordCount0 : coordCount0;
  for (int32_t v = 0; v < vCount; ++v) {
    const auto& point0 = texCoordCount0 > 0
                           ? fsubdiv0.point(std::max(0, texCoordToPoint0[v]))
                           : fsubdiv0.point(v);
    const auto& texCoord0 =
      texCoordCount0 > 0 ? fsubdiv0.texCoord(v) : Vec2<MeshType>(0.0);
    const std::array<double, 5> vertex0{
      point0[0], point0[1], point0[2], texCoord0[0], texCoord0[1]};
    map0[vertex0] = texCoordCount0 > 0 ? texCoordToPoint0[v] : v;
  }

  // Geometry parametrisation rec (after compression)
  auto fsubdiv1 = rec;
  fsubdiv1.subdivideMidPoint(params.liftingSubdivisionIterationCount);
  if (params.keepBaseMesh) {
    fsubdiv1.save(_keepFilesPathPrefix + "fr_" + std::to_string(frameIndex)
                  + "_mapping_fsubdiv1.ply");
  }
  const auto pointCount1 = fsubdiv1.pointCount();
  mapping.resize(pointCount1, -1);
  std::vector<bool> tags(pointCount1, false);
  for (int32_t t = 0, tcount = fsubdiv1.triangleCount(); t < tcount; ++t) {
    const auto& tri = fsubdiv1.triangle(t);
    const auto& triUV =
      fsubdiv1.texCoordCount() > 0 ? fsubdiv1.texCoordTriangle(t) : tri;
    for (int32_t k = 0; k < 3; ++k) {
      const auto indexPos = tri[k];
      if (tags[indexPos]) { continue; }
      tags[indexPos]                            = true;
      const auto                  indexTexCoord = triUV[k];
      const auto&                 point1        = fsubdiv1.point(indexPos);
      const auto&                 texCoord1     = fsubdiv1.texCoordCount() > 0
                                                    ? fsubdiv1.texCoord(indexTexCoord)
                                                    : Vec2<MeshType>(0.0);
      const std::array<double, 5> vertex1       = {
        point1[0], point1[1], point1[2], texCoord1[0], texCoord1[1]};
      const auto it = map0.find(vertex1);
      if (it != map0.end()) {
        mapping[indexPos] = map0[vertex1];
      } else {
        assert(0);
      }
    }
  }
  return true;
}

bool
VMCEncoder::addNeighbor(int32_t vertex1,
                        int32_t vertex2,
                        int32_t maxNumNeighborsMotion) {
  bool duplicate      = false;
  auto vertex         = vertex1;
  auto vertexNeighbor = vertex2;
  auto predCount      = numNeighborsMotion[vertex];
  predCount           = std::min(predCount, maxNumNeighborsMotion);
  if (vertex > vertexNeighbor) {  // Check if vertexNeighbor is available
    for (int32_t n = 0; n < predCount; ++n) {
      if (vertexAdjTableMotion[vertex * maxNumNeighborsMotion + n]
          == vertexNeighbor) {
        duplicate = true;
        break;
      }
    }
    if (!duplicate) {
      if (predCount == maxNumNeighborsMotion) {
        vertexAdjTableMotion[vertex * maxNumNeighborsMotion
                             + maxNumNeighborsMotion - 1] = vertexNeighbor;
      } else {
        vertexAdjTableMotion[vertex * maxNumNeighborsMotion + predCount] =
          vertexNeighbor;
        numNeighborsMotion[vertex] = predCount + 1;
      }
    }
  }
  duplicate      = false;
  vertex         = vertex2;
  vertexNeighbor = vertex1;
  predCount      = numNeighborsMotion[vertex];
  if (vertex > vertexNeighbor) {  // Check if vertexNeighbor is available
    for (int32_t n = 0; n < predCount; ++n) {
      if (vertexAdjTableMotion[vertex * maxNumNeighborsMotion + n]
          == vertexNeighbor) {
        duplicate = true;
        break;
      }
    }
    if (!duplicate) {
      if (predCount == maxNumNeighborsMotion) {
        vertexAdjTableMotion[vertex * maxNumNeighborsMotion
                             + maxNumNeighborsMotion - 1] = vertexNeighbor;
      } else {
        vertexAdjTableMotion[vertex * maxNumNeighborsMotion + predCount] =
          vertexNeighbor;
        numNeighborsMotion[vertex] = predCount + 1;
      }
    }
  }
  return true;
}

bool
VMCEncoder::computeVertexAdjTableMotion(
  const std::vector<Vec3<int32_t>>& triangles,
  int32_t                           vertexCount,
  int32_t                           maxNumNeighborsMotion) {
  const auto triangleCount = int32_t(triangles.size());
  // const auto vertexCount = int32_t(reference.size());
  if (vertexAdjTableMotion.size() < vertexCount * maxNumNeighborsMotion) {
    vertexAdjTableMotion.resize(vertexCount * maxNumNeighborsMotion);
  }
  if (numNeighborsMotion.size() < vertexCount) {
    numNeighborsMotion.resize(vertexCount);
  }
  for (int32_t v = 0; v < vertexCount; ++v) { numNeighborsMotion[v] = 0; }

  for (int32_t triangleIndex = 0; triangleIndex < triangleCount;
       ++triangleIndex) {
    const auto& tri = triangles[triangleIndex];
    assert(tri.i() >= 0 && tri.i() < vertexCount);
    assert(tri.j() >= 0 && tri.j() < vertexCount);
    assert(tri.k() >= 0 && tri.k() < vertexCount);
    // Add Neighbors
    addNeighbor(tri.i(), tri.j(), maxNumNeighborsMotion);
    addNeighbor(tri.i(), tri.k(), maxNumNeighborsMotion);
    addNeighbor(tri.j(), tri.k(), maxNumNeighborsMotion);
  }
  return true;
}

//----------------------------------------------------------------------------
BaseMeshType
VMCEncoder::chooseSkipOrInter(const std::vector<Vec3<int32_t>>& current,
                              const std::vector<Vec3<int32_t>>& reference) {
  const auto         pointCount = int32_t(current.size());
  VMCMotionACContext ctx;
  float              cost_inter = 0.0;
  float              cost_skip  = 0.0;
  float              lamda      = 6.25 * pointCount;
  for (int vindex = 0; vindex < pointCount; ++vindex) {
    const auto motion = current[vindex] - reference[vindex];
    for (int32_t k = 0; k < 3; ++k) {
      cost_skip += motion[k] > 0 ? float(motion[k]) : float(-motion[k]);
    }
    const auto res0  = motion;
    const auto bits0 = ctx.estimateBits(res0, 0);
    cost_inter += float(bits0);
  }
  cost_skip *= lamda;
  if (cost_skip > cost_inter) {
    return P_BASEMESH;
  } else {
    return SKIP_BASEMESH;
  }
}
//----------------------------------------------------------------------------
void
VMCEncoder::encodePredMode(EntropyEncoder&     arithmeticEncoder,
                           VMCMotionACContext& ctx,
                           int                 mode,
                           int                 maxMode) {
  if (maxMode == 0) return;

  int ctxIdx = 0;
  for (int i = 0; i < mode; i++) {
    arithmeticEncoder.encode(1, ctx.ctxPred[ctxIdx]);
    ctxIdx = 1;
  }

  if (mode != maxMode) arithmeticEncoder.encode(0, ctx.ctxPred[ctxIdx]);
}

bool
VMCEncoder::compressMotion(const VMCSubmesh&           refFrameInput,
                           std::vector<Vec3<int32_t>>& current,
                           BaseMeshSubmeshLayer&       bmsl,
                           const VMCEncoderParameters& param,
                           int32_t                     frameIndex) {
  printf("\tcompressMotion \n");
  const auto         pointCount  = int32_t(current.size());
  const auto         maxAcBufLen = pointCount * 3 * 4 + 1024;
  VMCMotionACContext ctx;
  EntropyEncoder     arithmeticEncoder;
  arithmeticEncoder.setBuffer(maxAcBufLen, nullptr);
  arithmeticEncoder.start();
  auto& triangles = refFrameInput.base.triangles();
  auto& reference = refFrameInput.qpositions;

  if (createVertexAdjTableMotion) {
    computeVertexAdjTableMotion(
      triangles, pointCount, param.maxNumNeighborsMotion);
    createVertexAdjTableMotion = false;
  }
  std::vector<int8_t>        available(pointCount, 0);
  std::vector<int8_t>        vtags(pointCount);
  std::vector<int32_t>       vadj;
  std::vector<int32_t>       tadj;
  std::vector<Vec3<int32_t>> motion(pointCount);
  for (int vindex = 0; vindex < pointCount; ++vindex) {
    motion[vindex] = current[vindex] - reference[vindex];
  }
  const auto        motionCount    = static_cast<int32_t>(motion.size());
  const auto        refPointCount  = static_cast<int32_t>(reference.size());
  VMCSubmesh        refFrame       = refFrameInput;
  int32_t           numFirstVertex = 0;
  int32_t           numDupVertex   = 0;
  int32_t           numDupDerived  = 0;
  int32_t           numDupSiged    = 0;
  std::vector<bool> mvSignalled(pointCount, 1);
  bool              copyMvPresent = false;
  findRepresentVerticesSimple(refFrame.baseRepVertexIndices, refFrame.base);

  for (int vindex = 0; vindex < pointCount; ++vindex) {
    auto refVertexIndex = refFrame.baseRepVertexIndices[vindex];
    if (vindex != refVertexIndex) {
      numDupVertex++;
      if (motion[vindex] == motion[refVertexIndex]) {
        mvSignalled[vindex] = 0;
        numDupDerived++;
      } else {
        numDupSiged++;
      }
    } else {
      numFirstVertex++;
    }
    copyMvPresent |= (mvSignalled[vindex] == 0);
  }

  if (param.motionWithoutDuplicatedVertices == 0) copyMvPresent = false;
  //  if(numDupDerived<motionCount*0.3)
  //    copyMvPresent=false;
  arithmeticEncoder.encode(copyMvPresent, ctx.ctxCopyPresentFlag);
  if (copyMvPresent) {
    for (int vindex = 0; vindex < pointCount; ++vindex) {
      arithmeticEncoder.encode(mvSignalled[vindex] == 0 ? 0 : 1,
                               ctx.ctxMvSignalledFlag);
    }
  } else {
    for (int vindex = 0; vindex < pointCount; ++vindex)
      mvSignalled[vindex] = 1;
  }

  printf("\t[simpleMD_f%d] numCurrentMeshSize: "
         "%zu\tnumRepVertex:%d\tnumDupVertex:%d\tnumMvSigSize: "
         "%d\tnumMvDerivedSize: %d\t",
         frameIndex,
         current.size(),
         numFirstVertex,
         numDupVertex,
         numDupSiged,
         numDupDerived);
  printf("copyMvPresent: %d\n", (int)copyMvPresent);
  fflush(stdout);

  int32_t remainP = motionCount;
  int32_t vindexS = 0, vindexE = 0, vCount = 0;
  while (remainP) {
    vindexS = vindexE;
    std::vector<std::vector<Vec3<int32_t>>> resVN(
      param.maxNumMotionVectorPredictor);
    std::vector<int32_t> bits(param.maxNumMotionVectorPredictor);
    for (int i = 0; i < param.maxNumMotionVectorPredictor; i++) {
      resVN[i].resize(0);
      bits[i] = ctx.estimatePredMode(i, param.maxNumMotionVectorPredictor - 1);
    }
    vCount         = 0;
    float skipcost = 0.0;
    while ((vCount < param.motionGroupSize) && (remainP)) {
      int32_t vindex0 = vindexE;
      ++vindexE;
      --remainP;
      int vindex = vindex0;
      if (mvSignalled[vindex0] == 0) { continue; }
      Vec3<int32_t> pred(0);
      int32_t       predCount = numNeighborsMotion[vindex];
      Vec3<int32_t> prednobias(0);
      for (int32_t i = 0; i < predCount; ++i) {
        const auto vindex1 =
          vertexAdjTableMotion[vindex * param.maxNumNeighborsMotion + i];
        const auto& mv1 = motion[vindex1];
        for (int32_t k = 0; k < 3; ++k) { pred[k] += mv1[k]; }
        prednobias = pred;
      }
      if (predCount > 1) {
        const auto bias = predCount >> 1;
        for (int32_t k = 0; k < 3; ++k) {
          pred[k]       = pred[k] >= 0 ? (pred[k] + bias) / predCount
                                       : -(-pred[k] + bias) / predCount;
          prednobias[k] = prednobias[k] / predCount;
        }
      }

      for (int i = 0; i < param.maxNumMotionVectorPredictor; i++) {
        auto res = motion[vindex0];
        res -= (i == 0) ? 0 : (i == 1) ? prednobias : pred;
        resVN[i].push_back(res);
        bits[i] += ctx.estimateRes(res);
      }
      ++vCount;
      for (int k = 0; k < 3; k++) { skipcost += abs(motion[vindex0][k]); }
    }
    std::vector<Vec3<int32_t>> resV;
    Vec3<int32_t>              res{};
    float                      lamda = 6.25 * 560;
    bool                       bskip = false;
    skipcost *= lamda;
    if (skipcost < *std::min_element(bits.begin(), bits.end())) {
      bskip = true;
      arithmeticEncoder.encode(1, ctx.ctxSkip);

      for (int vindex0 = vindexS; vindex0 < vindexE; ++vindex0) {
        if (mvSignalled[vindex0] == 0) { continue; }
        current[vindex0] = reference[vindex0];
        motion[vindex0]  = 0;
        for (int n = vindex0 + 1; n < pointCount; n++) {
          if (vindex0 == refFrame.baseRepVertexIndices[n]
              && mvSignalled[n] == 0) {
            current[n] = reference[vindex0];
            motion[n]  = 0;
          }
        }
      }
    } else {
      arithmeticEncoder.encode(0, ctx.ctxSkip);
    }

    if (!bskip) {
      int predIndex = std::distance(
        bits.begin(), std::min_element(bits.begin(), bits.end()));
      resV = resVN[predIndex];
      encodePredMode(arithmeticEncoder,
                     ctx,
                     predIndex,
                     param.maxNumMotionVectorPredictor - 1);
      vCount = -1;
      for (int vindex0 = vindexS; vindex0 < vindexE; ++vindex0) {
        if (mvSignalled[vindex0] == 0) { continue; }
        ++vCount;
        res = resV[vCount];
        for (int32_t k = 0; k < 3; ++k) {
          auto value = res[k];
          arithmeticEncoder.encode(static_cast<int>(value != 0),
                                   ctx.ctxCoeffGtN[0][k]);
          if (value == 0) { continue; }
          arithmeticEncoder.encode(static_cast<int>(value < 0),
                                   ctx.ctxSign[k]);
          value = std::abs(value) - 1;
          arithmeticEncoder.encode(static_cast<int>(value != 0),
                                   ctx.ctxCoeffGtN[1][k]);
          if (value == 0) { continue; }
          assert(value > 0);
          arithmeticEncoder.encodeExpGolomb(--value, 0, ctx.ctxCoeffRemPrefix);
        }
      }
    }
  }
  const auto length = arithmeticEncoder.stop();
  std::cout << "\tMotion byte count = " << length << '\n';
  assert(length <= std::numeric_limits<uint32_t>::max());
  auto& bmtdu = bmsl.getSubmeshDataunitInter();
  bmtdu.getCodedMeshDataUnit().resize(length);
  std::copy(arithmeticEncoder.buffer(),
            arithmeticEncoder.buffer() + length,
            bmtdu.getCodedMeshDataUnit().begin());
  return true;
}
//----------------------------------------------------------------------------

bool
VMCEncoder::compressBaseMesh(const std::vector<VMCSubmesh>& gof,
                             int32_t                        submeshIndex,
                             int32_t                        frameIndex,
                             VMCSubmesh&                    frame,
                             BaseMeshSubmeshLayer&          bmsl,
                             const VMCEncoderParameters&    params) {
  // if (!encodeFrameHeader(frameInfo, bitstream)) { return false; }
  const auto scalePosition =
    ((1 << params.qpPosition) - 1.0) / ((1 << params.bitDepthPosition) - 1.0);
  const auto scaleTexCoord  = std::pow(2.0, params.qpTexCoord) - 1.0;
  const auto iscalePosition = 1.0 / scalePosition;
  const auto iscaleTexCoord = 1.0 / scaleTexCoord;
  auto&      base           = frame.base;
  auto&      subdiv         = frame.subdiv;
  auto&      bmsh           = bmsl.getSubmeshHeader();
  bmsl.setFrameIndex(frameIndex);
  bmsl.setSubmeshIndex(submeshIndex);
  bmsh.setFrameIndex(frameIndex);
  bmsh.setSubmeshIndex(submeshIndex);
  bmsh.setSmhSubmeshFrameParameterSetId(0);  //TODO: [PSIDX] bmfps index
  bmsh.setSmhBasemeshFrmOrderCntLsb(frameIndex);
  bmsh.setSmhId(submeshIndex);

  // Save intermediate files
  std::string prefix = "";
  if (params.keepBaseMesh) {
    prefix = _keepFilesPathPrefix + "fr_" + std::to_string(frame.frameIndex);
    base.save(prefix + "_base_compress.ply");
    subdiv.save(prefix + "_subdiv_compress.ply");
  }
  if (frame.submeshType == I_BASEMESH) {
    std::cout << "\n(compressBaseMesh) FrameIndex: " << frame.frameIndex
              << " submeshIndex: " << submeshIndex
              << " submeshType: I_SUBMESH\n";
    bmsh.setSmhType(frame.submeshType);
    auto&      bmsdu        = bmsl.getSubmeshDataunitIntra();
    const auto texCoordBBox = base.texCoordBoundingBox();
    const auto delta        = texCoordBBox.max - texCoordBBox.min;
    const auto d            = std::max(delta[0], delta[1]);
    if (d > 2.0) {  // make sure texCoords are between 0.0 and 1.0
      const auto scale = 1.0 / (std::pow(2.0, params.bitDepthTexCoord) - 1.0);
      for (int32_t tc = 0, tccount = base.texCoordCount(); tc < tccount;
           ++tc) {
        base.setTexCoord(tc, base.texCoord(tc) * scale);
      }
    }
    //alter the base mesh in case we are deriving text coordinates at decoder
    if (params.iDeriveTextCoordFromPos > 0) {
      auto oBase                   = base;
      bool removeDuplicateVertices = (params.iDeriveTextCoordFromPos == 3);
      updateBaseMesh(oBase, base, frame.packedCCList, params);
      computeDracoMappingForOrthoAtlasUpdatedBaseMesh(
        oBase, base, frame, frame.frameIndex, params, removeDuplicateVertices);

    } else computeDracoMapping(base, frame.mapping, frame.frameIndex, params);
    if (params.keepBaseMesh) { base.save(prefix + "_post_mapping_base.ply"); }
    // quantize base mesh
    for (int32_t v = 0, vcount = base.pointCount(); v < vcount; ++v) {
      base.setPoint(v,
                    Clamp(Round(base.point(v) * scalePosition),
                          0.0,
                          ((1 << params.qpPosition) - 1.0)));
    }
    if (params.iDeriveTextCoordFromPos == 0) {
      // texture coordinates were sent inside the base mesh, performing de-quantization before coding
      for (int32_t tc = 0, tccount = base.texCoordCount(); tc < tccount;
           ++tc) {
        base.setTexCoord(tc, Round(base.texCoord(tc) * scaleTexCoord));
      }
    }

    // Save intermediate files
    if (params.keepBaseMesh) {
      base.save(prefix + "_post_mapping_base_quant.ply");
    }

    // Encode
    GeometryEncoderParameters encoderParams;
    encoderParams.qp_ = params.qpPosition;
    encoderParams.qt_ = params.qpTexCoord;
    encoderParams.qg_ = -1;
    if (params.iDeriveTextCoordFromPos
        == 1) {  //AJT::Added orthoAtlas related parts
      encoderParams.qt_ = std::ceil(std::log2(frame.packedCCList.size()));
      encoderParams.qg_ = -1;
    } else if (params.iDeriveTextCoordFromPos == 2) {
      encoderParams.qt_ = -1;
      encoderParams.qg_ = std::ceil(std::log2(frame.packedCCList.size()));
    }
    encoderParams.dracoUsePosition_  = params.dracoUsePosition;
    encoderParams.dracoUseUV_        = params.dracoUseUV;
    encoderParams.dracoMeshLossless_ = params.dracoMeshLossless;
    encoderParams.traversal_         = params.baseMeshVertexTraversal;
    encoderParams.reindexOutput_     = params.motionVertexTraversal;
    encoderParams.predCoder_         = params.predCoder;
    encoderParams.topoCoder_         = params.topoCoder;
    encoderParams.baseMeshDeduplicatePositions_ =
      params.baseMeshDeduplicatePositions;
    encoderParams.logFileName_ =
      (params.keepVideoFiles || params.keepPreMesh || params.keepBaseMesh)
        ? prefix
        : "";
    encoderParams.profile = params.profileGeometryCodec;
    TriangleMesh<MeshType> rec;
    std::vector<uint8_t>&  geometryBitstream = bmsdu.getCodedMeshDataUnit();
    auto encoder = GeometryEncoder<MeshType>::create(params.meshCodecId);
    printf("BaseMeshEnco: use_position = %d use_uv = %d mesh_lossless = %d \n",
           encoderParams.dracoUsePosition_,
           encoderParams.dracoUseUV_,
           encoderParams.dracoMeshLossless_);
    vmesh::tic("baseMeshEncode");
    encoder->encode(base, encoderParams, geometryBitstream, rec);
    vmesh::toc("baseMeshEncode");

    // Save intermediate files
    if (params.keepBaseMesh) {
      base.save(prefix + "_base_enc.ply");
      rec.save(prefix + "_base_rec.ply");
      save(prefix + "_base.drc", geometryBitstream);
    }

    // Round positions
    base = rec;
#if BUGFIX_ORTHOATLAS_INTER
    if (params.iDeriveTextCoordFromPos > 0) {
      frame.orthoAtlasUVderivationInfo = rec;
    }
#endif
    auto& qpositions = frame.qpositions;
    qpositions.resize(base.pointCount());
    for (int32_t v = 0, vcount = base.pointCount(); v < vcount; ++v) {
      qpositions[v] = base.point(v).round();
    }
    // reconstruct UV coordinates
    if (params.iDeriveTextCoordFromPos > 0) {
      // check the number of connected components
      int numCC = frame.packedCCList.size();
      // create the connected components
      std::vector<vmesh::ConnectedComponent<MeshType>> decodedCC;
      std::vector<vmesh::Box2<MeshType>>               bbBoxes;
      std::vector<int>                                 trianglePartition;
      decodedCC.resize(numCC);
      bbBoxes.resize(numCC);
      trianglePartition.resize(base.triangleCount(), -1);
      switch (params.iDeriveTextCoordFromPos) {
      default:
      case 1:  // using UV coordinates
      {
        for (int triIdx = 0; triIdx < base.triangleCount(); triIdx++) {
          auto tri    = base.triangle(triIdx);
          auto texTri = base.texCoordTriangle(triIdx);
          int  idxCC  = base.texCoord(texTri[0])[0];
          //now add the points
          trianglePartition[triIdx] = idxCC;
          for (int i = 0; i < 3; i++) {
            decodedCC[idxCC].addPoint(base.point(tri[i]) * iscalePosition);
          }
          decodedCC[idxCC].addTriangle(decodedCC[idxCC].points().size() - 3,
                                       decodedCC[idxCC].points().size() - 2,
                                       decodedCC[idxCC].points().size() - 1);
        }
        base.texCoords().clear();
        base.texCoordTriangles().clear();
        break;
      }
      case 2:  // using FaceID
      {
        for (int triIdx = 0; triIdx < base.triangleCount(); triIdx++) {
          auto tri   = base.triangle(triIdx);
          auto idxCC = base.faceId(triIdx);
          //now add the points
          trianglePartition[triIdx] = idxCC;
          for (int i = 0; i < 3; i++) {
            decodedCC[idxCC].addPoint(base.point(tri[i]) * iscalePosition);
          }
          decodedCC[idxCC].addTriangle(decodedCC[idxCC].points().size() - 3,
                                       decodedCC[idxCC].points().size() - 2,
                                       decodedCC[idxCC].points().size() - 1);
        }
        break;
      }
      case 3:  // using connected components -> connectivity from texture coordinates
      {
        std::vector<int> partition;
        numCC = ExtractConnectedComponents(
          base.triangles(), base.pointCount(), base, partition);
        decodedCC.resize(numCC);
        for (int triIdx = 0; triIdx < base.triangleCount(); triIdx++) {
          auto tri   = base.triangle(triIdx);
          int  idxCC = partition[triIdx];
          //now add the points
          for (int i = 0; i < 3; i++) {
            decodedCC[idxCC].addPoint(base.point(tri[i]) * iscalePosition);
          }
          decodedCC[idxCC].addTriangle(decodedCC[idxCC].points().size() - 3,
                                       decodedCC[idxCC].points().size() - 2,
                                       decodedCC[idxCC].points().size() - 1);
        }
        // index sorting
        std::vector<int> sortedIndex(numCC);
        for (int val = 0; val < numCC; val++) sortedIndex[val] = val;
        std::sort(sortedIndex.begin(), sortedIndex.end(), [&](int a, int b) {
          return (decodedCC[a].area() > decodedCC[b].area());
        });
        for (int triIdx = 0; triIdx < base.triangleCount(); triIdx++) {
          int idxCC = partition[triIdx];
          //now add the points
          trianglePartition[triIdx] =
            std::find(sortedIndex.begin(), sortedIndex.end(), idxCC)
            - sortedIndex.begin();
        }
        // vector sorting
        std::sort(
          decodedCC.begin(),
          decodedCC.end(),
          [&](ConnectedComponent<MeshType> a, ConnectedComponent<MeshType> b) {
            return (a.area() > b.area());
          });
        //now search for the packedList that is corresponding to the decodedCC
        std::vector<vmesh::ConnectedComponent<MeshType>> reorderedPackedCCList;
        for (int idxCC = 0; idxCC < numCC; idxCC++) {
          double bestIntersectVolume = 0.0;
          double bestAreaDiff        = std::numeric_limits<double>::max();
          int    foundIdx            = -1;
          int    foundIdxByVolume    = -1;
          int    foundIdxByArea      = -1;
          auto   decBB               = decodedCC[idxCC].boundingBox();
          auto   decArea             = decodedCC[idxCC].area();
          for (int idxPackedCCList = 0;
               idxPackedCCList < frame.packedCCList.size();
               idxPackedCCList++) {
            //they have to have the same number of triangles
            if (frame.packedCCList[idxPackedCCList].triangleCount()
                != decodedCC[idxCC].triangleCount())
              continue;
            //bounding boxes should intersect
            auto packedListBB =
              frame.packedCCList[idxPackedCCList].boundingBox();
            if (decBB.intersects(packedListBB)) {
              //the match will be the one with the higher intersection volume
              auto intersectVolume = (decBB & packedListBB).volume();
              if (intersectVolume > bestIntersectVolume) {
                bestIntersectVolume = intersectVolume;
                foundIdxByVolume    = idxPackedCCList;
              }
            }
            auto areaDiff =
              std::abs(frame.packedCCList[idxPackedCCList].area() - decArea);
            if (areaDiff < bestAreaDiff) {
              bestAreaDiff   = areaDiff;
              foundIdxByArea = idxPackedCCList;
            }
          }
          if (foundIdxByVolume != foundIdxByArea) {
            if (foundIdxByVolume == -1) {
              //case of degenerate bounding box (plane), so we need to use the area
              foundIdx = foundIdxByArea;
            } else {
              //choose intersection of volume over area
              foundIdx = foundIdxByVolume;
            }
          } else {
            foundIdx = foundIdxByVolume;
          }
          reorderedPackedCCList.push_back(frame.packedCCList[foundIdx]);
          frame.packedCCList.erase(frame.packedCCList.begin() + foundIdx);
        }
        //now save the reordered list in the frame structure
        frame.packedCCList = reorderedPackedCCList;
        // now remove duplicate points for the base mesh to recover the correct normal
        std::vector<Vec3<MeshType>> pointsOutput;
        std::vector<Triangle>       trianglesOutput;
        std::vector<int32_t>        mapping;
        UnifyVertices(base.points(),
                      base.triangles(),
                      pointsOutput,
                      trianglesOutput,
                      mapping);
        swap(base.points(), pointsOutput);
        swap(base.triangles(), trianglesOutput);
        RemoveDegeneratedTriangles(base);
        //regenerate qpositions
        auto& qpositions = frame.qpositions;
        qpositions.resize(base.pointCount());
        for (int32_t v = 0, vcount = base.pointCount(); v < vcount; ++v) {
          qpositions[v] = base.point(v).round();
        }
        break;
      }
      }
      // create the homography transform
      for (int idxCC = 0; idxCC < numCC; idxCC++) {
        // load the parameters from the bitstream (orientation, projection direction, etc.)
        decodedCC[idxCC].setProjection(
          frame.packedCCList[idxCC].getProjection());
        decodedCC[idxCC].setOrientation(
          frame.packedCCList[idxCC].getOrientation());
        decodedCC[idxCC].setU0(frame.packedCCList[idxCC].getU0());
        decodedCC[idxCC].setV0(frame.packedCCList[idxCC].getV0());
        decodedCC[idxCC].setSizeU(frame.packedCCList[idxCC].getSizeU());
        decodedCC[idxCC].setSizeV(frame.packedCCList[idxCC].getSizeV());
        decodedCC[idxCC].setScale(frame.packedCCList[idxCC].getScale());
        // calculate the bounding box
        bbBoxes[idxCC] = decodedCC[idxCC].boundingBoxProjected(
          frame.packedCCList[idxCC].getProjection());
#if DEBUG_ORTHO
        if (params.keepIntermediateFiles) {
          auto prefixDEBUG =
            prefix + "_transmitted_CC#" + std::to_string(idxCC);
          decodedCC[idxCC].save(prefixDEBUG + "_ENC.obj");
        }
#endif
      }
      // create the (u,v) coordinate from (x,y,z) and the corresponding homography transform
      base.texCoordTriangles().resize(base.triangleCount());
      for (int triIdx = 0; triIdx < base.triangleCount(); triIdx++) {
        auto tri   = base.triangle(triIdx);
        int  idxCC = trianglePartition[triIdx];
        int  uvIdx[3];
        //int  texParamWidth = params.texParamWidth;
        //int  texParamHeight = params.texParamHeight;
        int texParamWidth  = params.texturePackingWidth;
        int texParamHeight = params.texturePackingHeight;

        for (int i = 0; i < 3; i++) {
          auto newUV =
            decodedCC[idxCC].convert(base.point(tri[i]) * iscalePosition,
                                     bbBoxes[idxCC],
                                     texParamWidth,
                                     texParamHeight,
                                     params.gutter,
                                     (1 << params.log2GeometryVideoBlockSize));
          //check if the newUV already exist
          auto pos =
            std::find(base.texCoords().begin(), base.texCoords().end(), newUV);
          if (pos == base.texCoords().end()) {
            uvIdx[i] = base.texCoords().size();
            base.addTexCoord(newUV);
          } else {
            uvIdx[i] = pos - base.texCoords().begin();
          }
        }
        //for degenerate triangles in 2D, since it can happen, but the saveOBJ function complains, we will create a new UV coordinate
        if (uvIdx[0] == uvIdx[1] && uvIdx[0] == uvIdx[2]) {
          uvIdx[1] = base.texCoords().size();
          base.addTexCoord(base.texCoords()[uvIdx[0]]);
          uvIdx[2] = base.texCoords().size();
          base.addTexCoord(base.texCoords()[uvIdx[0]]);
        } else if (uvIdx[0] == uvIdx[1]) {
          uvIdx[1] = base.texCoords().size();
          base.addTexCoord(base.texCoords()[uvIdx[0]]);
        } else if (uvIdx[0] == uvIdx[2]) {
          uvIdx[2] = base.texCoords().size();
          base.addTexCoord(base.texCoords()[uvIdx[0]]);
        } else if (uvIdx[1] == uvIdx[2]) {
          uvIdx[2] = base.texCoords().size();
          base.addTexCoord(base.texCoords()[uvIdx[1]]);
        }
        base.setTexCoordTriangle(
          triIdx, vmesh::Triangle(uvIdx[0], uvIdx[1], uvIdx[2]));
      }
      // Save intermediate files
      if (params.keepIntermediateFiles) {
        base.save(prefix + "_base_recon_uv.ply");
      }
    } else {
      // texture coordinates were sent inside the base mesh, so now we need to reverse the quantization
      for (int32_t tc = 0, tccount = base.texCoordCount(); tc < tccount;
           ++tc) {
        base.setTexCoord(tc, base.texCoord(tc) * iscaleTexCoord);
      }
    }
    createVertexAdjTableMotion = true;
  } else {
    bmsh.setSmhType(P_BASEMESH);
    auto& bmsdu = bmsl.getSubmeshDataunitInter();

    //TODO: update gof to reference list
    //frame.referenceFrameIndex : 0~31
    const auto& refFrame             = gof[frame.referenceFrameIndex];
    auto&       mapping              = frame.mapping;
    auto&       qpositions           = frame.qpositions;
    mapping                          = refFrame.mapping;
    const auto pointCountRecBaseMesh = refFrame.base.pointCount();
    qpositions.resize(pointCountRecBaseMesh);
    for (int32_t v = 0; v < pointCountRecBaseMesh; ++v) {
      assert(mapping[v] >= 0 && mapping[v] < base.pointCount());
      qpositions[v] = (base.point(mapping[v]) * scalePosition).round();
    }
    base = refFrame.base;
    for (int32_t v = 0, vcount = base.pointCount(); v < vcount; ++v) {
      base.point(v) = qpositions[v];
    }
    // decide to use P_BASEMESH or SKIP_BASEMESH
    auto frameInfoInterOrSkipType =
      chooseSkipOrInter(qpositions, refFrame.qpositions);
    if (frameInfoInterOrSkipType == P_BASEMESH) {
      std::cout << "\n(compressBaseMesh) FrameIndex: " << frame.frameIndex
                << " submeshIndex: " << submeshIndex
                << " submeshType: P_SUBMESH\t";
      std::cout << "referenceFrameIndex : " << frame.referenceFrameIndex
                << " \n";
      fflush(stdout);
      compressMotion(refFrame, qpositions, bmsl, params, frame.frameIndex);
      for (int32_t v = 0, vcount = base.pointCount(); v < vcount; ++v) {
        base.point(v) = qpositions[v];
      }
#if BUGFIX_ORTHOATLAS_INTER
      // reconstruct UV coordinates
      if (params.iDeriveTextCoordFromPos > 0) {
        createTextureCoordinates(frame,
                                 refFrame,  //base,
                                 submeshIndex,
                                 frameIndex,
                                 params);
        frame.orthoAtlasUVderivationInfo = refFrame.orthoAtlasUVderivationInfo;
      }
#endif
    } else if (frameInfoInterOrSkipType == SKIP_BASEMESH) {
      bmsh.setSmhType(SKIP_BASEMESH);
      std::cout << "(compressBaseMesh) FrameIndex: " << frame.frameIndex
                << " submeshIndex: " << submeshIndex
                << " submeshType: SKIP_SUBMESH\t";
      std::cout << "frameInfo.referenceFrameIndex : "
                << frame.referenceFrameIndex << " \n";
      //      printf("Skip: index = %d ref = %d \n",
      //             frameInfo.frameIndex,
      //             frameInfo.referenceFrameIndex);
      fflush(stdout);

      // copy and quantize base mesh
      qpositions = refFrame.qpositions;
      base       = refFrame.base;
      for (int32_t v = 0, vcount = base.pointCount(); v < vcount; ++v) {
        base.point(v) = qpositions[v];
      }
#if BUGFIX_ORTHOATLAS_INTER
      // reconstruct UV coordinates
      if (params.iDeriveTextCoordFromPos > 0) {
        createTextureCoordinates(frame,
                                 refFrame,  //base,
                                 submeshIndex,
                                 frameIndex,
                                 params);
        frame.orthoAtlasUVderivationInfo = refFrame.orthoAtlasUVderivationInfo;
      }
#endif
    }
  }
  for (int32_t v = 0, vcount = base.pointCount(); v < vcount; ++v) {
    base.setPoint(v, base.point(v) * iscalePosition);
  }
  //note : base is overwritten by reconstructed base
  return true;
}

//----------------------------------------------------------------------------
bool
VMCEncoder::computeDisplacements(VMCSubmesh&                   frame,
                                 int32_t                       submeshIndex,
                                 int32_t                       frameIndex,
                                 const TriangleMesh<MeshType>& rec,
                                 const VMCEncoderParameters&   params) {
  const auto& subdiv = frame.subdiv;
  auto&       disp   = frame.disp;
  disp.resize(rec.pointCount());
  for (int32_t v = 0, vcount = rec.pointCount(); v < vcount; ++v) {
    if (params.displacementCoordinateSystem
        == DisplacementCoordinateSystem::LOCAL) {
      const auto     n = rec.normal(v);
      Vec3<MeshType> t{};
      Vec3<MeshType> b{};
      computeLocalCoordinatesSystem(n, t, b);
      const auto& pt0   = rec.point(v);
      const auto& pt1   = subdiv.point(v);
      const auto  delta = pt1 - pt0;
      disp[v]           = Vec3<MeshType>(delta * n, delta * t, delta * b);
    } else {
      disp[v] = subdiv.point(v) - rec.point(v);
    }
  }
  return true;
}

//----------------------------------------------------------------------------
void
VMCEncoder::fillDisZeros(VMCSubmesh&                 frame,
                         const VMCEncoderParameters& params) {
  const auto& infoLevelOfDetails = frame.subdivInfoLevelOfDetails;
  const auto  lodCount           = int32_t(infoLevelOfDetails.size());
  auto&       disp               = frame.disp;
  assert(lodCount > 0);
  if (lodCount > 1) {
    const auto vcount0        = infoLevelOfDetails[lodCount - 2].pointCount;
    const auto vcount1        = infoLevelOfDetails[lodCount - 1].pointCount;
    const auto dispDimensions = params.applyOneDimensionalDisplacement ? 1 : 3;
    int32_t    count_not_zero = 0;

    for (int32_t v = vcount0; v < vcount1; v++) {
      auto   d       = disp[v];
      double modulus = 0.0;
      if (dispDimensions == 1) {
        modulus = abs(d[0]);
      } else {
        modulus = d.norm();
      }
      if (modulus > 0.0) { count_not_zero++; }
    }
    double         a         = count_not_zero;
    double         b         = vcount1 - vcount0;
    double         propotion = a / b;
    Vec3<MeshType> Zero{0, 0, 0};
    if (propotion <= params.displacementFillZerosThreshold) {
      std::fill(disp.begin() + vcount0, disp.begin() + vcount1, Zero);
    }
  }
}

//----------------------------------------------------------------------------

bool
VMCEncoder::quantizeDisplacements(VMCSubmesh&                 frame,
                                  const VMCEncoderParameters& params) {
  const auto& infoLevelOfDetails = frame.subdivInfoLevelOfDetails;
  const auto  lodCount           = int32_t(infoLevelOfDetails.size());
  assert(lodCount > 0);
  const auto dispDimensions = params.applyOneDimensionalDisplacement ? 1 : 3;
  std::vector<std::vector<double>> scales(
    lodCount, std::vector<double>(dispDimensions, 0));
  double halfVBD = (1 << params.geometryVideoBitDepth) / 2;
  if (params.lodDisplacementQuantizationFlag) {
    for (int32_t it = 0; it < lodCount; ++it) {
      auto& scale = scales[it];
      for (int32_t k = 0; k < dispDimensions; ++k) {
        const auto qp =
          params.liftingQuantizationParametersPerLevelOfDetails[it][k];
        if (params.displacementQuantizationType
            == DisplacementQuantizationType::ADAPTIVE)
          scale[k] = qp;
        else
          scale[k] = qp >= 0
                       ? pow(2.0,
                             16 + params.bitDepthOffset
                               - params.bitDepthPosition + (4 - qp) / 6.0)
                       : 0.0;
      }
    }
  } else {
    std::vector<double> lodScale(dispDimensions);
    auto&               scale = scales[0];
    for (int32_t k = 0; k < dispDimensions; ++k) {
      const auto qp = (int32_t)params.liftingQP[k];
      if (params.displacementQuantizationType
          == DisplacementQuantizationType::ADAPTIVE)
        scale[k] = qp;
      else
        scale[k] = qp >= 0 ? pow(2.0,
                                 16 + params.bitDepthOffset
                                   - params.bitDepthPosition + (4 - qp) / 6.0)
                           : 0.0;
      lodScale[k] = 1.0 / (double)params.liftingLevelOfDetailInverseScale[k];
      //printf("%d\tqp %d\tscale %f\tlodScale %f\n", k, qp, scale[k], lodScale[k]);
    }
    for (int32_t it = 1; it < lodCount; ++it) {
      for (int32_t k = 0; k < dispDimensions; ++k) {
        scales[it][k] = scales[it - 1][k] * lodScale[k];
      }
    }
  }
  auto& disp = frame.disp;
  for (int32_t it = 0, vcount0 = 0; it < lodCount; ++it) {
    const auto& scale   = scales[it];
    const auto  vcount1 = infoLevelOfDetails[it].pointCount;
    for (int32_t v = vcount0; v < vcount1; ++v) {
      auto& d = disp[v];
      for (int32_t k = 0; k < dispDimensions; ++k) {
        d[k] = d[k] >= 0.0
                 ? std::floor(d[k] * scale[k] + params.liftingBias[k])
                 : -std::floor(-d[k] * scale[k] + params.liftingBias[k]);
        // clipping to allowed bitdepth
        if (d[k] > +(halfVBD - 1)) d[k] = +(halfVBD - 1);
        if (d[k] < -(halfVBD - 1)) d[k] = -(halfVBD - 1);
      }
    }
    vcount0 = vcount1;
  }
  return true;
}

//----------------------------------------------------------------------------
#if LOD_PACKING
bool
VMCEncoder::computeDisplacementVideoFrame(std::vector<Vec3<MeshType>>& disp,
                                          const VMCSubmesh&            frame,
                                          int32_t          submeshIndex,
                                          int32_t          frameIndex,
                                          Frame<uint16_t>& dispVideoFrame,
                                          const VMCEncoderParameters& params) {
  int32_t    geometryVideoBlockSize = (1 << params.log2GeometryVideoBlockSize);
  const auto pixelsPerBlock = geometryVideoBlockSize * geometryVideoBlockSize;
  const auto shift      = uint16_t((1 << params.geometryVideoBitDepth) >> 1);
  const auto planeCount = dispVideoFrame.planeCount();
  for (int32_t p = 0; p < planeCount; ++p) {
    dispVideoFrame.plane(p).fill(shift);
  }
  //allocate packing structures
  int              pointCount = disp.size();
  int              numLods    = frame.subdivInfoLevelOfDetails.size();
  std::vector<int> numBlocksInLod;
  numBlocksInLod.resize(numLods, 0);
  std::vector<int> vStart;
  vStart.resize(numLods, 0);
  std::vector<int> vEnd;
  vEnd.resize(numLods, 0);
  int              lodExtraPixels = 0;
  std::vector<int> startBlock;
  startBlock.resize(numLods, 0);
  //initialize packing structures
  if (numLods <= 1) {
    numBlocksInLod[0] = (pointCount + pixelsPerBlock - 1) / pixelsPerBlock;
    lodExtraPixels += (numBlocksInLod[0] * pixelsPerBlock) - pointCount;
    vStart[0]     = 0;
    vEnd[0]       = pointCount;
    startBlock[0] = 0;
  } else {
    numBlocksInLod[0] =
      (frame.subdivInfoLevelOfDetails[0].pointCount + pixelsPerBlock - 1)
      / pixelsPerBlock;
    lodExtraPixels += (numBlocksInLod[0] * pixelsPerBlock)
                      - frame.subdivInfoLevelOfDetails[0].pointCount;
    vStart[0]     = 0;
    vEnd[0]       = frame.subdivInfoLevelOfDetails[0].pointCount;
    startBlock[0] = 0;
  }
  for (int i = 1; i < numLods; i++) {
    auto& prevlod        = frame.subdivInfoLevelOfDetails[i - 1];
    auto& lod            = frame.subdivInfoLevelOfDetails[i];
    int   numPointsInLoD = lod.pointCount - prevlod.pointCount;
    numBlocksInLod[i] = (numPointsInLoD + pixelsPerBlock - 1) / pixelsPerBlock;
    lodExtraPixels += (numBlocksInLod[i] * pixelsPerBlock) - numPointsInLoD;
    vStart[i]     = prevlod.pointCount;
    vEnd[i]       = lod.pointCount;
    startBlock[i] = numBlocksInLod[i - 1] + startBlock[i - 1];
  }
  const auto blockCount =
    (disp.size() + lodExtraPixels + pixelsPerBlock - 1) / pixelsPerBlock;
  const auto displacementVideoHeightInBlocks =
    (blockCount + params.geometryVideoWidthInBlocks - 1)
    / params.geometryVideoWidthInBlocks;
  const auto origHeight =
    displacementVideoHeightInBlocks * geometryVideoBlockSize;
  const int32_t totalBlocksInVideoFrame =
    (dispVideoFrame.width() * origHeight) / pixelsPerBlock;
  const int32_t geometryVideoWidthInBlocks =
    dispVideoFrame.width() / geometryVideoBlockSize;
  for (int32_t lodIdx = 0; lodIdx < numLods; lodIdx++) {
    for (int32_t v = vStart[lodIdx]; v < vEnd[lodIdx]; ++v) {
      const auto& d = disp[v];
      auto        blockIndex =
        (v - vStart[lodIdx]) / pixelsPerBlock + startBlock[lodIdx];
      auto indexWithinBlock = (v - vStart[lodIdx]) % pixelsPerBlock;
      if (params.displacementReversePacking) {
        blockIndex       = totalBlocksInVideoFrame - 1 - blockIndex;
        indexWithinBlock = pixelsPerBlock - 1 - indexWithinBlock;
      }
      const auto x0 =
        (blockIndex % geometryVideoWidthInBlocks) * geometryVideoBlockSize;
      const auto y0 =
        (blockIndex / geometryVideoWidthInBlocks) * geometryVideoBlockSize;
      const int32_t dispDim = params.applyOneDimensionalDisplacement ? 1 : 3;
      int32_t       x       = 0;
      int32_t       y       = 0;
      computeMorton2D(indexWithinBlock, x, y);
      assert(x < geometryVideoBlockSize);
      assert(y < geometryVideoBlockSize);

      const auto x1 = x0 + x;
      const auto y1 = y0 + y;
      for (int32_t p = 0; p < dispDim; ++p) {
        const auto dshift = int32_t(shift + d[p]);
        assert(dshift >= 0 && dshift < (1 << params.geometryVideoBitDepth));
        if ((params.displacementVideoChromaFormat == 0
             && !params.applyOneDimensionalDisplacement)
            || params.displacementVideoChromaFormat == 1
            || params.displacementVideoChromaFormat == 2) {
          dispVideoFrame.plane(0).set(
            p * origHeight + y1, x1, uint16_t(dshift));
        } else {
          dispVideoFrame.plane(p).set(y1, x1, uint16_t(dshift));
        }
      }
    }
  }
  return true;
}
#else
bool
VMCEncoder::computeDisplacementVideoFrame(std::vector<Vec3<MeshType>>& disp,
                                          int32_t          submeshIndex,
                                          int32_t          frameIndex,
                                          Frame<uint16_t>& dispVideoFrame,
                                          const VMCEncoderParameters& params) {
  int32_t    geometryVideoBlockSize = (1 << params.log2GeometryVideoBlockSize);
  const auto pixelsPerBlock = geometryVideoBlockSize * geometryVideoBlockSize;
  const auto shift      = uint16_t((1 << params.geometryVideoBitDepth) >> 1);
  const auto planeCount = dispVideoFrame.planeCount();
  for (int32_t p = 0; p < planeCount; ++p) {
    dispVideoFrame.plane(p).fill(shift);
  }

  //start = width*origHeight - 1;
  const auto blockCount = (disp.size() + pixelsPerBlock - 1) / pixelsPerBlock;
  const auto displacementVideoHeightInBlocks =
    (blockCount + params.geometryVideoWidthInBlocks - 1)
    / params.geometryVideoWidthInBlocks;
  const auto origHeight =
    displacementVideoHeightInBlocks * geometryVideoBlockSize;
  const int32_t start = dispVideoFrame.width() * origHeight - 1;
  int           geometryVideoWidthInBlocks = (int32_t)std::ceil(
    (double)dispVideoFrame.width() / (double)geometryVideoBlockSize);
  for (int32_t v = 0, vcount = int32_t(disp.size()); v < vcount; ++v) {
    // to do: optimize power of 2
    const auto& d          = disp[v];
    const auto  v0         = params.displacementReversePacking ? start - v : v;
    const auto  blockIndex = v0 / pixelsPerBlock;
    const auto  indexWithinBlock = v0 % pixelsPerBlock;
    const auto  x0 =
      (blockIndex % geometryVideoWidthInBlocks) * geometryVideoBlockSize;
    const auto y0 =
      (blockIndex / geometryVideoWidthInBlocks) * geometryVideoBlockSize;
    const int32_t dispDim = params.applyOneDimensionalDisplacement ? 1 : 3;
    int32_t       x       = 0;
    int32_t       y       = 0;
    computeMorton2D(indexWithinBlock, x, y);
    assert(x < geometryVideoBlockSize);
    assert(y < geometryVideoBlockSize);

    const auto x1 = x0 + x;
    const auto y1 = y0 + y;
    for (int32_t p = 0; p < dispDim; ++p) {
      const auto dshift = int32_t(shift + d[p]);
      assert(dshift >= 0 && dshift < (1 << params.geometryVideoBitDepth));
      if ((params.displacementVideoChromaFormat == 0
           && !params.applyOneDimensionalDisplacement)
          || params.displacementVideoChromaFormat == 1
          || params.displacementVideoChromaFormat == 2) {
        dispVideoFrame.plane(0).set(p * origHeight + y1, x1, uint16_t(dshift));
      } else {
        dispVideoFrame.plane(p).set(y1, x1, uint16_t(dshift));
      }
    }
  }
  return true;
}
#endif
//----------------------------------------------------------------------------
bool
VMCEncoder::compressVideoGeo(std::vector<std::vector<vmesh::VMCSubmesh>>&
                                              encSubmeshes,  //[submesh][frame]
                             int32_t          frameCount,
                             V3cBitstream&    syntax,
                             V3CParameterSet& vps,
                             const VMCEncoderParameters& params) {
  auto colourSpaceDispVideo = ColourSpace::YUV420p;
  //ColourSpace colourSpaceDispVideo = (ColourSpace) params.displacementVideoChromaFormat;
  if (params.displacementVideoChromaFormat == 0) {
    colourSpaceDispVideo = ColourSpace::YUV400p;
  } else if (params.displacementVideoChromaFormat == 1) {
    colourSpaceDispVideo = ColourSpace::YUV420p;
  } else if (params.displacementVideoChromaFormat == 2) {
    colourSpaceDispVideo = ColourSpace::YUV422p;
  } else if (params.displacementVideoChromaFormat == 3) {
    colourSpaceDispVideo = ColourSpace::YUV444p;
  } else {
    colourSpaceDispVideo = ColourSpace::UNKNOW;
  }
  FrameSequence<uint16_t> dispVideo;
  dispVideo.resize(geometryVideoSize.first,
                   geometryVideoSize.second,
                   colourSpaceDispVideo,
                   frameCount,
                   uint16_t((1 << params.geometryVideoBitDepth) >> 1));
  //dispVideo.resize(geometryVideoSize.first, geometryVideoSize.second, colourSpaceDispVideo, frameCount);
  for (int32_t frameIdx = 0; frameIdx < frameCount; frameIdx++) {
    auto& dispVideoFrame = dispVideo.frame(frameIdx);
    if (encSubmeshes.size() == 1)
      computeDisplacementVideoFrame(encSubmeshes[0][frameIdx].disp,
#if LOD_PACKING
                                    encSubmeshes[0][frameIdx],
#endif
                                    0,
                                    frameIdx,
                                    dispVideoFrame,
                                    params);
    else {
      for (int32_t submeshIdx = 0; submeshIdx < encSubmeshes.size();
           submeshIdx++) {
        Frame<uint16_t> submeshDispFrame;
        auto            sizeX = subGeometryVideoSize[submeshIdx].first;
        auto            sizeY = subGeometryVideoSize[submeshIdx].second;
        auto            posX  = subGeometryVideoTL[submeshIdx].first;
        auto            posY  = subGeometryVideoTL[submeshIdx].second;

        submeshDispFrame.resize(
          subGeometryVideoSize[submeshIdx].first,
          subGeometryVideoSize[submeshIdx].second,
          colourSpaceDispVideo,
          uint16_t((1 << params.geometryVideoBitDepth) >> 1));
        //submeshDispFrame.resize(sizeX, sizeY, colourSpaceDispVideo);
        computeDisplacementVideoFrame(encSubmeshes[submeshIdx][frameIdx].disp,
#if LOD_PACKING
                                      encSubmeshes[submeshIdx][frameIdx],
#endif
                                      submeshIdx,
                                      frameIdx,
                                      submeshDispFrame,
                                      params);

        int videoWidth  = dispVideo.width();
        int videoHeight = dispVideo.height();
        int startOffset = posY * videoWidth + posX;
        int planeCount  = colourSpaceDispVideo == ColourSpace::YUV444p ? 3 : 1;
        //NOTE : posX, posY, sizeX, sizeY are used for both Y and U/V since planeCount>1 only when YUV444p
        for (int p = 0; p < planeCount; p++) {
          for (int y = 0; y < sizeY; y++) {
            auto* submeshFramePos =
              submeshDispFrame.plane(p).buffer().data() + sizeX * y;
            auto* framePos = dispVideo.frame(frameIdx).plane(p).buffer().data()
                             + startOffset + videoWidth * y;
            memcpy(framePos, submeshFramePos, sizeX * sizeof(uint16_t));
          }
        }
      }  //submesh
    }    //else
  }      //frame

  FrameSequence<uint16_t> dispVideoRec;
  dispVideoRec.resize(geometryVideoSize.first,
                      geometryVideoSize.second,
                      colourSpaceDispVideo,
                      frameCount);
  // Encode displacements video
  auto& geometryVideoSubstream = syntax.addVideoSubstream(V3C_GVD);
  geometryVideoSubstream.setAtlasId(
    vps.getAtlasId(vps.getV3CParameterSetId()));
  geometryVideoSubstream.setV3CParameterSetId(vps.getV3CParameterSetId());
  if (!compressDisplacementsVideo(
        dispVideo, dispVideoRec, geometryVideoSubstream, frameCount, params)) {
    std::cout << "compress Displacement (Video) failed\n";
    return false;
  }

  //reconstruct displacement
  for (int32_t frameIdx = 0; frameIdx < frameCount; frameIdx++) {
    auto submeshCount = encSubmeshes.size();
    for (int32_t submeshIdx = 0; submeshIdx < submeshCount; submeshIdx++) {
      auto& rec = reconSubdivmeshes_[submeshIdx][frameIdx];
      if (params.checksum) {
        Checksum checksum;
        std::cout
          << "**********************************************************\n";
        std::string eString = "frame " + std::to_string(frameIdx) + "\tREC["
                              + std::to_string(submeshIdx) + "] ";
        checksum.print(rec, eString);
        std::cout
          << "**********************************************************\n";
      }

      if (submeshCount == 1) {
        reconstructDisplacementFromVideoFrame(
          dispVideoRec.frame(frameIdx),
#if LOD_PACKING
          encSubmeshes[submeshIdx][frameIdx].subdivInfoLevelOfDetails.size()
            - 1,
          encSubmeshes[submeshIdx][frameIdx].subdivInfoLevelOfDetails,
#endif
          encSubmeshes[submeshIdx][frameIdx].disp,
          rec,
          submeshIdx,
          frameIdx,
          (1 << params.log2GeometryVideoBlockSize),
          params.geometryVideoBitDepth,
          params.applyOneDimensionalDisplacement,
          params.displacementReversePacking,
          (ColourSpace)params.displacementVideoChromaFormat);
      } else {
        Frame<uint16_t> submeshDispFrame;
        auto            sizeX = subGeometryVideoSize[submeshIdx].first;
        auto            sizeY = subGeometryVideoSize[submeshIdx].second;
        auto            posX  = subGeometryVideoTL[submeshIdx].first;
        auto            posY  = subGeometryVideoTL[submeshIdx].second;
        submeshDispFrame.resize(sizeX, sizeY, colourSpaceDispVideo);

        int videoWidth  = dispVideoRec.width();
        int videoHeight = dispVideoRec.height();
        int startOffset = posY * videoWidth + posX;
        int planeCount  = colourSpaceDispVideo == ColourSpace::YUV444p ? 3 : 1;
        //NOTE : posX, posY, sizeX, sizeY are used for both Y and U/V since planeCount>1 only when YUV444p
        //printf("sumbesh[%d] posX :%d\tposY: %d\tsizeXxsizeY : %dx%d\tvideoWidthxvideoHeight: %dx%d\n",submeshIdx, posX, posY, sizeX, sizeY, videoWidth, videoHeight);
        for (int p = 0; p < planeCount; p++) {
          for (int y = 0; y < sizeY; y++) {
            auto* submeshFramePos =
              submeshDispFrame.plane(p).buffer().data() + sizeX * y;
            auto* recFramePos =
              dispVideoRec.frame(frameIdx).plane(p).buffer().data()
              + startOffset + videoWidth * y;
            memcpy(submeshFramePos, recFramePos, sizeX * sizeof(uint16_t));
          }
        }
        reconstructDisplacementFromVideoFrame(
          submeshDispFrame,
#if LOD_PACKING
          encSubmeshes[submeshIdx][frameIdx].subdivInfoLevelOfDetails.size()
            - 1,
          encSubmeshes[submeshIdx][frameIdx].subdivInfoLevelOfDetails,
#endif
          encSubmeshes[submeshIdx][frameIdx].disp,
          rec,
          submeshIdx,
          frameIdx,
          (1 << params.log2GeometryVideoBlockSize),
          params.geometryVideoBitDepth,
          params.applyOneDimensionalDisplacement,
          params.displacementReversePacking,
          (ColourSpace)params.displacementVideoChromaFormat);
      }

      if (params.checksum) {
        Checksum checksum;
        std::cout
          << "**********************************************************\n";
        std::string eString = "frame " + std::to_string(frameIdx)
                              + "\t(recon)submeshDisp["
                              + std::to_string(submeshIdx) + "] ";
        checksum.print(encSubmeshes[submeshIdx][frameIdx].disp, eString);
        std::cout
          << "**********************************************************\n";
      }

      auto& submeshRecDisp = encSubmeshes[submeshIdx][frameIdx].disp;
      if (params.lodDisplacementQuantizationFlag) {
        std::vector<std::vector<uint32_t>> qpLod(
          params.liftingQuantizationParametersPerLevelOfDetails.size());
        for (int i = 0;
             i < params.liftingQuantizationParametersPerLevelOfDetails.size();
             i++) {
          qpLod[i].resize(3);
          qpLod[i][0] =
            params.liftingQuantizationParametersPerLevelOfDetails[i][0];
          qpLod[i][1] =
            params.liftingQuantizationParametersPerLevelOfDetails[i][1];
          qpLod[i][2] =
            params.liftingQuantizationParametersPerLevelOfDetails[i][2];
        }
        inverseQuantizeDisplacements(encSubmeshes[submeshIdx][frameIdx],
                                     submeshIdx,
                                     frameIdx,
                                     params.bitDepthPosition,
                                     params.bitDepthOffset,
                                     qpLod,
                                     params.displacementQuantizationType);
      } else {
        inverseQuantizeDisplacements(encSubmeshes[submeshIdx][frameIdx],
                                     submeshIdx,
                                     frameIdx,
                                     params.bitDepthPosition,
                                     params.bitDepthOffset,
                                     params.liftingLevelOfDetailInverseScale,
                                     params.liftingQP,
                                     params.displacementQuantizationType);
      }

      if (params.checksum) {
        Checksum checksum;
        std::cout
          << "**********************************************************\n";
        std::string eString = "frame " + std::to_string(frameIdx)
                              + "\tdeQsubmeshDisp["
                              + std::to_string(submeshIdx) + "] ";
        checksum.print(submeshRecDisp, eString);
        std::cout
          << "**********************************************************\n";
      }
      //mesh.h
      computeInverseLinearLifting(
        submeshRecDisp,
        encSubmeshes[submeshIdx][frameIdx].subdivInfoLevelOfDetails,
        encSubmeshes[submeshIdx][frameIdx].subdivEdges,
        pow(2, params.liftingLog2PredictionWeight),
        pow(2, params.liftingLog2UpdateWeight),
        params.liftingSkipUpdate,
        params.liftingAdaptiveUpdateWeightFlag,
        params.liftingUpdateWeightNumerator,
        params.liftingUpdateWeightDenominator);
      if (params.checksum) {
        Checksum checksum;
        std::cout
          << "**********************************************************\n";
        std::string eString = "frame " + std::to_string(frameIdx)
                              + "\tinvTrsubmeshDisp["
                              + std::to_string(submeshIdx) + "] ";
        checksum.print(submeshRecDisp, eString);
        std::cout
          << "**********************************************************\n";
      }
      applyDisplacements(encSubmeshes[submeshIdx][frameIdx],
                         params.bitDepthPosition,
                         rec,
                         params.displacementCoordinateSystem);
      if (params.checksum) {
        Checksum checksum;
        std::cout
          << "**********************************************************\n";
        std::string eString = "frame " + std::to_string(frameIdx)
                              + "\treconFinal[" + std::to_string(submeshIdx)
                              + "] ";
        checksum.print(rec, eString);
        std::cout
          << "**********************************************************\n";
      }
    }  //submesh
  }
  return true;
}
#include <future>
#include <vector>
bool
VMCEncoder::compressVideoAtt(std::vector<std::vector<vmesh::VMCSubmesh>>&
                                              encSubmeshes,  //[submesh][frame]
                             Sequence&        reconstruct,
                             int32_t          submeshCount,
                             int32_t          frameCount,
                             int32_t          frameOffset,
                             V3cBitstream&    syntax,
                             V3CParameterSet& vps,
                             const VMCEncoderParameters& params) {
  vmesh::FrameSequence<uint16_t> textures16bits;
#if 1
  if (submeshCount != 1) {
    std::cout << "***subtexture placement---------------------------\n";
    for (int32_t submeshIdx = 0; submeshIdx < submeshCount; submeshIdx++) {
      std::cout << "subTexture[" << submeshIdx
                << "] pos: " << subTextureVideoTL[submeshIdx].first << ","
                << subTextureVideoTL[submeshIdx].second;
      std::cout << " size: " << subTextureVideoSize[submeshIdx].first << "x"
                << subTextureVideoSize[submeshIdx].second << "\n";
    }
  }
#endif
  reconstruct.textures().resize(
    params.encodeTextureVideo ? params.textureWidth : 1,
    params.encodeTextureVideo ? params.textureHeight : 1,
    ColourSpace::BGR444p,
    frameCount);
  std::vector<Plane<uint8_t>> oneOccupancySequence(frameCount);
  
  //기본 코드
  // for (int32_t frameIndex = 0; frameIndex < frameCount; ++frameIndex) {
  //   Frame<uint8_t> sourceTexture;
  //   auto           sourceTexturePath = inputTexturePath_;
  //   if (!sourceTexture.load(sourceTexturePath,
  //                           frameIndex + frameOffset + startFrame_)) {
  //     printf("fail to load texture : %s frame %d\n",
  //            inputTexturePath_.c_str(),
  //            frameIndex + frameOffset + startFrame_);
  //     exit(2);
  //   };
  //   Frame<uint16_t> oneTrTexture;
  //   oneTrTexture.resize(
  //     params.textureWidth, params.textureHeight, sourceAttributeColourSpace_);
  //   bool enablePadding           = true;
  //   enablePadding                = (params.numSubmesh == 1);
  //   Plane<uint8_t>& oneOccupancy = oneOccupancySequence[frameIndex];
  //   if (!enablePadding)
  //     oneOccupancy.resize(params.textureWidth, params.textureHeight);

  //   for (int32_t submeshIdx = 0; submeshIdx < submeshCount; submeshIdx++) {
  //     vmesh::TriangleMesh<MeshType> sourceMesh;
  //     auto                          sourceMeshPath = inputMeshPath_;
  //     if (params.numSubmesh != 1) {
  //       sourceMeshPath = inputSubmeshPaths_[submeshIdx];
  //     }
  //     if (!sourceMesh.load(sourceMeshPath,
  //                          frameIndex + frameOffset + startFrame_)) {
  //       printf("fail to load mesh : %s frame %d submesh %d\n",
  //              sourceMeshPath.c_str(),
  //              frameIndex + frameOffset + startFrame_,
  //              submeshIdx);
  //       exit(2);
  //     }

  //     Frame<uint8_t> subTexture;
  //     auto           subTextureWidth  = params.textureWidth;
  //     auto           subTextureHeight = params.textureHeight;

  //     if (params.numSubmesh != 1) {
  //       //predefined submesh texture image size
  //       subTextureWidth  = subTextureVideoSize[submeshIdx].first;
  //       subTextureHeight = subTextureVideoSize[submeshIdx].second;
  //     }
  //     subTexture.resize(
  //       subTextureWidth, subTextureHeight, sourceAttributeColourSpace_);
  //     TriangleMesh<MeshType>& recSubmesh =
  //       reconSubdivmeshes_[submeshIdx][frameIndex];

  //     Plane<uint8_t> occupancy;
  //     tic("ColorTransfer");
  //     if (params.textureTransferEnable) {
  //       TransferColor  transferColor;
  //       auto&          refMesh        = sourceMesh;
  //       auto&          refTexture     = sourceTexture;
  //       auto&          targetMesh     = recSubmesh;
  //       auto&          targetTexture  = subTexture;
  //       bool           usePastTexture = false;
  //       Frame<uint8_t> pastTexture;
  //       //TODO: [sw] reconstruct.texture memory management
  //       if (submeshCount == 1 && params.textureTransferCopyBackground
  //           && frameIndex > 0
  //           && encSubmeshes[submeshIdx][frameIndex].submeshType
  //                == P_BASEMESH) {
  //         //occupancy map will be the same as the reference, so use the background from reference as well
  //         pastTexture = reconstruct.texture(
  //           encSubmeshes[submeshIdx][frameIndex].referenceFrameIndex);
  //         //std::string filename = "_test_"+std::to_string(frameIndex)+".png";
  //         //pastTexture.save(filename);
  //         usePastTexture = true;
  //       }
  //       if (!transferColor.transfer(refMesh,
  //                                   refTexture,
  //                                   targetMesh,
  //                                   targetTexture,
  //                                   usePastTexture,
  //                                   pastTexture,
  //                                   params,
  //                                   occupancy,
  //                                   enablePadding)) {
  //         printf("fail to transferTexture\n");
  //         return false;
  //       }
  //     } else {
  //       //subTexture = sourceTexture;
  //       //reconstruct.texture(frameIndex) = sourceTexture;
  //       if (submeshCount == 1) {
  //         subTexture = sourceTexture;
  //       } else {
  //         for (int32_t i = 0; i < oneTrTexture.planeCount(); i++) {
  //           for (int32_t y = subTextureVideoTL[submeshIdx].second;
  //                y < (subTextureVideoTL[submeshIdx].second
  //                     + subTextureVideoSize[submeshIdx].second);
  //                y++) {
  //             for (int32_t x = subTextureVideoTL[submeshIdx].first;
  //                  x < (subTextureVideoTL[submeshIdx].first
  //                       + subTextureVideoSize[submeshIdx].first);
  //                  x++) {
  //               auto v = sourceTexture.plane(i).get(y, x);
  //               subTexture.plane(i).set(
  //                 (y - subTextureVideoTL[submeshIdx].second),
  //                 (x - subTextureVideoTL[submeshIdx].first),
  //                 v);
  //             }
  //           }
  //         }
  //       }
  //     }
  //     toc("ColorTransfer");

  //     if (params.checksum) {
  //       Checksum checksumRec;
  //       std::cout
  //         << "**********************************************************\n";
  //       std::string eString = "frame " + std::to_string(frameIndex)
  //                             + "\tTextureTred[" + std::to_string(submeshIdx)
  //                             + "] ";
  //       checksumRec.print(subTexture, eString);
  //       std::cout
  //         << "**********************************************************\n";
  //     }

  //     placeTextures(frameIndex,
  //                   submeshIdx,
  //                   submeshCount,
  //                   subTexture,
  //                   oneTrTexture,
  //                   occupancy,
  //                   oneOccupancy,
  //                   !enablePadding && params.textureTransferEnable,
  //                   params);
  //   }  //submeshIdx
  //   if (!enablePadding && params.textureTransferEnable
  //       && params.textureTransferPaddingMethod != PaddingMethod::NONE) {
  //     std::cout << "background Filling : " << oneTrTexture.width() << "x"
  //               << oneTrTexture.height() << "\n";
  //     //NOTE: textureBackgroundFilling is the same as dilateTexture but the first input is in uint16_t instead of uint_8
  //     textureBackgroundFilling(oneTrTexture, oneOccupancy, params);
  //   }
  //   reconstruct.texture(frameIndex) = oneTrTexture;
  //   convertTextureImage(oneTrTexture,
  //                       frameIndex,
  //                       sourceAttributeColourSpace_,
  //                       sourceAttributeBitdetph_,
  //                       videoAttributeColourSpace_,
  //                       videoAttributeBitdetph_,
  //                       params.textureVideoDownsampleFilter,
  //                       params.textureVideoFullRange);
  //   textures16bits.frames().push_back(oneTrTexture);
  // }  //frameIndex

  // 병렬화된 루프
  std::vector<std::future<bool>> futures;
  std::mutex mtx;  // 동기화를 위한 mutex

  for (int32_t frameIndex = 0; frameIndex < frameCount; ++frameIndex) {
    futures.push_back(std::async(std::launch::async, [&, frameIndex]() -> bool {
      Frame<uint8_t> sourceTexture;
      auto           sourceTexturePath = inputTexturePath_;
      if (!sourceTexture.load(sourceTexturePath,
                              frameIndex + frameOffset + startFrame_)) {
        printf("fail to load texture : %s frame %d\n",
               inputTexturePath_.c_str(),
               frameIndex + frameOffset + startFrame_);
        exit(2);
      };
      Frame<uint16_t> oneTrTexture;
      oneTrTexture.resize(
        params.textureWidth, params.textureHeight, sourceAttributeColourSpace_);
      bool enablePadding           = true;
      enablePadding                = (params.numSubmesh == 1);
      Plane<uint8_t>& oneOccupancy = oneOccupancySequence[frameIndex];
      if (!enablePadding)
        oneOccupancy.resize(params.textureWidth, params.textureHeight);

      for (int32_t submeshIdx = 0; submeshIdx < submeshCount; submeshIdx++) {
        vmesh::TriangleMesh<MeshType> sourceMesh;
        auto                          sourceMeshPath = inputMeshPath_;
        if (params.numSubmesh != 1) {
          sourceMeshPath = inputSubmeshPaths_[submeshIdx];
        }
        if (!sourceMesh.load(sourceMeshPath,
                             frameIndex + frameOffset + startFrame_)) {
          printf("fail to load mesh : %s frame %d submesh %d\n",
                 sourceMeshPath.c_str(),
                 frameIndex + frameOffset + startFrame_,
                 submeshIdx);
          exit(2);
        }

        Frame<uint8_t> subTexture;
        auto           subTextureWidth  = params.textureWidth;
        auto           subTextureHeight = params.textureHeight;

        if (params.numSubmesh != 1) {
          subTextureWidth  = subTextureVideoSize[submeshIdx].first;
          subTextureHeight = subTextureVideoSize[submeshIdx].second;
        }
        subTexture.resize(
          subTextureWidth, subTextureHeight, sourceAttributeColourSpace_);
        TriangleMesh<MeshType>& recSubmesh =
          reconSubdivmeshes_[submeshIdx][frameIndex];

        Plane<uint8_t> occupancy;
        tic("ColorTransfer");
        if (params.textureTransferEnable) {
          TransferColor  transferColor;
          auto&          refMesh        = sourceMesh;
          auto&          refTexture     = sourceTexture;
          auto&          targetMesh     = recSubmesh;
          auto&          targetTexture  = subTexture;
          bool           usePastTexture = false;
          Frame<uint8_t> pastTexture;
          if (submeshCount == 1 && params.textureTransferCopyBackground
              && frameIndex > 0
              && encSubmeshes[submeshIdx][frameIndex].submeshType
                   == P_BASEMESH) {
            pastTexture = reconstruct.texture(
              encSubmeshes[submeshIdx][frameIndex].referenceFrameIndex);
            usePastTexture = true;
          }
          if (!transferColor.transfer(refMesh,
                                      refTexture,
                                      targetMesh,
                                      targetTexture,
                                      usePastTexture,
                                      pastTexture,
                                      params,
                                      occupancy,
                                      enablePadding)) {
            printf("fail to transferTexture\n");
            return false;
          }
        } else {
          if (submeshCount == 1) {
            subTexture = sourceTexture;
          } else {
            for (int32_t i = 0; i < oneTrTexture.planeCount(); i++) {
              for (int32_t y = subTextureVideoTL[submeshIdx].second;
                   y < (subTextureVideoTL[submeshIdx].second
                        + subTextureVideoSize[submeshIdx].second);
                   y++) {
                for (int32_t x = subTextureVideoTL[submeshIdx].first;
                     x < (subTextureVideoTL[submeshIdx].first
                          + subTextureVideoSize[submeshIdx].first);
                     x++) {
                  auto v = sourceTexture.plane(i).get(y, x);
                  subTexture.plane(i).set(
                    (y - subTextureVideoTL[submeshIdx].second),
                    (x - subTextureVideoTL[submeshIdx].first),
                    v);
                }
              }
            }
          }
        }
        toc("ColorTransfer");

        if (params.checksum) {
          Checksum checksumRec;
          std::cout
            << "**********************************************************\n";
          std::string eString = "frame " + std::to_string(frameIndex)
                                + "\tTextureTred[" + std::to_string(submeshIdx)
                                + "] ";
          checksumRec.print(subTexture, eString);
          std::cout
            << "**********************************************************\n";
        }

        placeTextures(frameIndex,
                      submeshIdx,
                      submeshCount,
                      subTexture,
                      oneTrTexture,
                      occupancy,
                      oneOccupancy,
                      !enablePadding && params.textureTransferEnable,
                      params);
      }  //submeshIdx
      if (!enablePadding && params.textureTransferEnable
          && params.textureTransferPaddingMethod != PaddingMethod::NONE) {
        std::cout << "background Filling : " << oneTrTexture.width() << "x"
                  << oneTrTexture.height() << "\n";
        textureBackgroundFilling(oneTrTexture, oneOccupancy, params);
      }

      {
        std::lock_guard<std::mutex> lock(mtx);
        reconstruct.texture(frameIndex) = oneTrTexture;
        convertTextureImage(oneTrTexture,
                            frameIndex,
                            sourceAttributeColourSpace_,
                            sourceAttributeBitdetph_,
                            videoAttributeColourSpace_,
                            videoAttributeBitdetph_,
                            params.textureVideoDownsampleFilter,
                            params.textureVideoFullRange);
        textures16bits.frames().push_back(oneTrTexture);
      }
      return true;
    }));  // frameIndex
  }

  // 모든 작업이 완료될 때까지 대기하고 결과를 확인합니다.
  for (auto& future : futures) {
      if (!future.get()) {
          // 하나라도 실패하면 전체 함수를 실패로 처리합니다.
          return false;
      }
  }

  if (params.useOccMapRDO) {
    create3DMotionEstimationFiles(oneOccupancySequence, params.occMapFilename);
  }
  std::cout << '\n';
  // compress texture
  auto& attributeVideoSubstream = syntax.addVideoSubstream(V3C_AVD);
  attributeVideoSubstream.setAtlasId(
    vps.getAtlasId(vps.getV3CParameterSetId()));
  attributeVideoSubstream.setV3CParameterSetId(vps.getV3CParameterSetId());
  bool retTexCoding = compressTextureVideo(
    attributeVideoSubstream, textures16bits, reconstruct, frameOffset, params);

  return retTexCoding;
}

//----------------------------------------------------------------------------
void
VMCEncoder::create3DMotionEstimationFiles(
  std::vector<Plane<uint8_t>>& occupancySequence,
  const std::string&           path) {
  FILE*   occupancyFile = fopen(path.c_str(), "wb");
  int32_t frameSize =
    occupancySequence[0].width() * occupancySequence[0].height();
  unsigned char* occFileData = new unsigned char[frameSize];

  for (size_t frIdx = 0; frIdx < occupancySequence.size(); ++frIdx) {
    auto&    frame   = occupancySequence[frIdx];
    uint32_t zeroVal = 0, oneVal = 1;
    uint32_t val255 = 255;
    for (int y = 0; y < frame.height(); y++) {
      for (int x = 0; x < frame.width(); x++) {
        occFileData[y * frame.width() + x] = (frame.get(y, x) > 0) ? 1 : 0;
      }
    }
    fwrite(occFileData, sizeof(unsigned char), frameSize, occupancyFile);
  }  //fIdx
  fclose(occupancyFile);
  delete[] occFileData;
}

//----------------------------------------------------------------------------
bool
VMCEncoder::initialize(int32_t                     submeshCount,
                       int32_t                     frameCount,
                       int32_t                     submeshIndex,
                       const VMCEncoderParameters& params) {
  setSubtextureVideoSize(params, submeshCount);

  if (subGeometryVideoSize.size() == 0)
    subGeometryVideoSize.resize(submeshCount);
  if (subGeometryVideoTL.size() == 0)
    subGeometryVideoTL.resize(submeshCount, std::pair<int32_t, int32_t>(0, 0));
  if (reconBasemeshes_.size() == 0)
    reconBasemeshes_.resize(submeshCount);  //[submesh][#frame]
  if (reconSubdivmeshes_.size() == 0)
    reconSubdivmeshes_.resize(submeshCount);  //[submesh][#frame]

  //reconBasemeshes_[submeshIndex].resize(frameCount);
  //reconSubdivmeshes_[submeshIndex].resize(frameCount);

  return 0;
}
//----------------------------------------------------------------------------
std::vector<std::string>
split(std::string str, std::string separator) {
  if (separator == "") return {str};
  std::vector<std::string> result;
  std::string              tstr = str + separator;
  long                     l = tstr.length(), sl = separator.length();
  std::string::size_type   pos = 0, prev = 0;

  for (; pos < l && (pos = tstr.find(separator, pos)) != std::string::npos;
       prev = (pos += sl)) {
    result.emplace_back(tstr, prev, pos - prev);
  }
  return result;
}
//----------------------------------------------------------------------------
bool
VMCEncoder::compress(const VMCGroupOfFramesInfo&     gofInfoSrc,
                     const Sequence&                 source,
                     std::vector<vmesh::VMCSubmesh>& gof,
                     V3cBitstream&                   syntax,
                     V3CParameterSet&                vps,
                     int32_t                         submeshIndex,
                     int32_t                         submeshCount,
                     VMCEncoderParameters&           params) {
  auto          gofInfo             = gofInfoSrc;
  const int32_t frameCount          = gofInfo.frameCount_;
  int32_t       lastIntraFrameIndex = 0;
  //initialize(submeshCount, frameCount, submeshIndex, params);
  reconBasemeshes_[submeshIndex].resize(frameCount);
  reconSubdivmeshes_[submeshIndex].resize(frameCount);

  gof.resize(source.frameCount());
  printf("Compress: frameCount = %d \n", frameCount);
  fflush(stdout);

  //save packing order of the first frame for orthoAtlas
  int              orientationCount = params.use45DegreeProjection ? 18 : 6;
  std::vector<int> catOrderGof(orientationCount, -1);

  //variables for orthoAtlas based on all frames
  int maxOccupiedU       = 0;
  int maxOccupiedV       = 0;
  int globalMaxOccupiedU = 0;
  int globalMaxOccupiedV = 0;

  for (int32_t frameIndex = 0; frameIndex < frameCount; ++frameIndex) {
    auto& frame        = gof[frameIndex];
    frame.frameIndex   = frameIndex;
    frame.submeshIndex = submeshIndex;
    VMCSubmesh previousFrame;
    previousFrame.frameIndex = -1;
    if (params.bTemporalStabilization && (frameIndex > 0)) {
      previousFrame            = gof[frameIndex - 1];
      previousFrame.frameIndex = frameIndex - 1;
    }
    if (params.baseIsSrc && params.subdivIsBase) {
      if (params.baseIsSrc) { frame.base = source.mesh(frameIndex); }
      if (params.subdivIsBase) {
        auto& frameInfo = gofInfo.frameInfo(frameIndex);
        frame.subdiv    = frame.base;
        if (params.subdivInter && frameInfo.referenceFrameIndex != -1) {
          frameInfo.referenceFrameIndex = frameInfo.frameIndex - 1;
        }
      }
    } else {
      TriangleMesh<MeshType> decimate;
      decimateInput(source.mesh(frameIndex),
                    submeshIndex,
                    frameIndex,
                    frame,
                    decimate,
                    params);

      size_t texParamWidth  = params.texParamWidth;
      size_t texParamHeight = params.texParamHeight;
      if (submeshCount != 1) {
        //TODO: [sw] disable subTexture (if sectioned texture images are not desired, different function is required here)
        if (subTextureVideoSize.size() != submeshCount
            || subTextureVideoTL.size() != submeshCount) {
          std::cout << "subTexture size information is required\n";
          exit(-12);
        }
        double targetVideoWidthRatio =
          (double)subTextureVideoSize[submeshIndex].first
          / params.textureWidth;
        double targetVideoHeightRatio =
          (double)subTextureVideoSize[submeshIndex].second
          / params.textureHeight;
        texParamWidth *=
          std::min(targetVideoWidthRatio, targetVideoHeightRatio);
        texParamHeight *=
          std::min(targetVideoWidthRatio, targetVideoHeightRatio);
      }
      TriangleMesh<MeshType>& decimateTexture = frame.decimateTexture;
      textureParametrization(submeshIndex,
                             frameIndex,
                             decimate,
                             decimateTexture,
                             texParamWidth,
                             texParamHeight,
                             params,
                             frame.packedCCList,
                             previousFrame.packedCCList,
                             catOrderGof,
                             maxOccupiedU,
                             maxOccupiedV);
      decimate.clear();
      geometryParametrization(gof,
                              gofInfo.frameInfo(frameIndex),
                              //gofInfo,
                              frame,
                              submeshIndex,
                              frameIndex,
                              source.mesh(frameIndex),
                              params,
                              lastIntraFrameIndex);
      if (params.subdivIsBase) { frame.subdiv = frame.base; }
    }

    if (globalMaxOccupiedU < maxOccupiedU) globalMaxOccupiedU = maxOccupiedU;
    if (globalMaxOccupiedV < maxOccupiedV) globalMaxOccupiedV = maxOccupiedV;
  }

  if (params.textureParameterizationType == 1 && params.packingType == 3) {
    //set width and height based on all frames
    auto geometryVideoBlockSize = (1 << params.log2GeometryVideoBlockSize);

    auto globalMaxOccupiedWidth  = globalMaxOccupiedU * geometryVideoBlockSize;
    auto globalMaxOccupiedHeight = globalMaxOccupiedV * geometryVideoBlockSize;

    //for update uv
    int occupancySizeV, occupancySizeU;

    //flexible packing (firstly set to four times the textureParametrization size, it will be adjusted after packing all frames)
    occupancySizeV = std::ceil((double)params.texParamHeight * 4
                               / (double)geometryVideoBlockSize);
    occupancySizeU = std::ceil((double)params.texParamWidth * 4
                               / (double)geometryVideoBlockSize);

    //Remove non-occupied area
    double texturePackingWidthNewTemp = globalMaxOccupiedWidth + params.gutter;
    double texturePackingHeightNewTemp =
      globalMaxOccupiedHeight + params.gutter;

    //coded frame size must be a multiple of the minimum CU size and displacementVideoBlockSize
    int MaxCUWidth, MaxCUHeight, MaxPartitionDepth;

    std::fstream textureVideoEncoderConfig;
    textureVideoEncoderConfig.open(params.textureVideoEncoderConfig,
                                   std::ios::in);  //read
    if (textureVideoEncoderConfig.is_open()) {
      std::string line;
      while (getline(textureVideoEncoderConfig, line)) {
        int pos = line.find("MaxCUWidth");
        if (pos != std::string::npos) {
          std::vector<std::string> ary1 = split(line, ":");
          std::vector<std::string> ary2 = split(ary1[1], "#");
          MaxCUWidth                    = stoi(ary2[0]);
        }
        pos = line.find("MaxCUHeight");
        if (pos != std::string::npos) {
          std::vector<std::string> ary1 = split(line, ":");
          std::vector<std::string> ary2 = split(ary1[1], "#");
          MaxCUHeight                   = stoi(ary2[0]);
        }
        pos = line.find("MaxPartitionDepth");
        if (pos != std::string::npos) {
          std::vector<std::string> ary1 = split(line, ":");
          std::vector<std::string> ary2 = split(ary1[1], "#");
          MaxPartitionDepth             = stoi(ary2[0]);
        }
      }
      textureVideoEncoderConfig.close();
    }

    int minCUwidth  = MaxCUWidth >> (MaxPartitionDepth - 1);
    int minCUheight = MaxCUHeight >> (MaxPartitionDepth - 1);

    params.minCUwidth  = minCUwidth;
    params.minCUheight = minCUheight;

    texturePackingWidthNewTemp =
      ceil(texturePackingWidthNewTemp / minCUwidth) * minCUwidth;
    texturePackingHeightNewTemp =
      ceil(texturePackingHeightNewTemp / minCUheight) * minCUheight;
    texturePackingWidthNewTemp =
      ceil(texturePackingWidthNewTemp / geometryVideoBlockSize)
      * geometryVideoBlockSize;
    texturePackingHeightNewTemp =
      ceil(texturePackingHeightNewTemp / geometryVideoBlockSize)
      * geometryVideoBlockSize;

    int texturePackingWidthNew  = texturePackingWidthNewTemp;
    int texturePackingHeightNew = texturePackingHeightNewTemp;

    //update encode texture size
    if (params.updateTextureSize > 0) {
      if (submeshIndex == 0) {
        params.textureWidth  = texturePackingWidthNew;
        params.textureHeight = texturePackingHeightNew;
      } else {
        params.textureWidth =
          std::max(params.textureWidth, texturePackingWidthNew);
        params.textureHeight =
          std::max(params.textureHeight, texturePackingHeightNew);
      }
      std::cout << "[GOF:" << gofInfo.index_
                << ", submeshIndex:" << submeshIndex << "]"
                << "Texture size is updated to (" << params.textureWidth
                << ", " << params.textureHeight << ")." << std::endl;
    }
    params.texturePackingWidth  = texturePackingWidthNew;
    params.texturePackingHeight = texturePackingHeightNew;

    auto& adStream = syntax.getAtlasDataStream();
    //update projection parameters
    for (auto& afps : adStream.getAtlasFrameParameterSetList()) {
      auto& afpsVdmcExt = afps.getAfveExtension();
      auto& meshInfo    = afpsVdmcExt.getAtlasFrameMeshInformation();

      afpsVdmcExt.getProjectionTextcoordWidth(submeshIndex) =
        texturePackingWidthNew;
      afpsVdmcExt.getProjectionTextcoordHeight(submeshIndex) =
        texturePackingHeightNew;
    }

    //update uv
    double scaleNewToTempWidth =
      occupancySizeU * (double)geometryVideoBlockSize / texturePackingWidthNew;
    double scaleNewToTempHeight = occupancySizeV
                                  * (double)geometryVideoBlockSize
                                  / texturePackingHeightNew;

    std::cout << "scaleNewToTempWidth : " << scaleNewToTempWidth << std::endl;
    std::cout << "scaleNewToTempHeight : " << scaleNewToTempWidth << std::endl;

    for (int32_t frameIndex = 0; frameIndex < frameCount; ++frameIndex) {
      auto& frame = gof[frameIndex];

      //update uv
      for (auto& uv : frame.base.texCoords()) {
        uv[0] *= scaleNewToTempWidth;
        uv[1] *= scaleNewToTempHeight;
      }
    }
  }

  //Copy preprocessing info to compression info
  printf("Copy Preprocessing info to compression info\n");
  printf("\tFrame reference structure after preporcessing : Submesh[ %d ]\n",
         submeshIndex);
  gofInfo.trace();

  fflush(stdout);
  for (int32_t frameIndex = 0; frameIndex < frameCount; ++frameIndex) {
    auto&       frame     = gof[frameIndex];
    const auto& frameInfo = gofInfo.frameInfo(frameIndex);
    frame.submeshType     = frameInfo.type;
    frame.referenceFrameIndex =
      frameInfo
        .referenceFrameIndex;  //NOTE: the values are absolute frameIndex within the sequence (0~30 = current frameIndex(0~31)-1)
    frame.frameIndex   = frameIndex;
    frame.submeshIndex = submeshIndex;

    printf(
      "Frame %2d: type = %s base = %6d points subdiv = %6d points Ref = %d \n",
      frameIndex,
      toString(frame.submeshType).c_str(),
      frame.base.pointCount(),
      frame.subdiv.pointCount(),
      frame.referenceFrameIndex);
    // Save intermediate files
    if (params.keepBaseMesh) {
      auto prefix = _keepFilesPathPrefix + "fr_" + std::to_string(frameIndex);
      frame.base.save(prefix + "_base_org.ply");
      frame.subdiv.save(prefix + "_subdiv_org.ply");
    }
  }

  // Unify vertices
  printf("UnifyVertices \n");
  fflush(stdout);
  unifyVertices(gofInfo, gof, params);

  printf("************************************************\n");
  printf("**************** Compress total frameCount %d\n", frameCount);
  printf("************************************************\n");
  auto& baseMesh = syntax.getBaseMeshDataStream();
  for (int32_t frameIndex = 0; frameIndex < frameCount; ++frameIndex) {
    auto& frame = gof[frameIndex];
    auto& rec   = reconSubdivmeshes_[submeshIndex][frameIndex];
    auto& bmsl  = baseMesh.addBaseMeshSubmeshLayer();
    //TODO: [reference buffer] gof should be replaced with the reference mesh buffers(list)
    compressBaseMesh(gof, submeshIndex, frameIndex, frame, bmsl, params);
    if (params.checksum) {
      auto&       frame = gof[frameIndex];
      Checksum    checksum;
      std::string eString =
        "VpsId: " + std::to_string(vps.getV3CParameterSetId()) + " Frame[ "
        + std::to_string(frameIndex) + " ]submesh["
        + std::to_string(submeshIndex) + "]\tRecBase ";
      checksum.print(frame.base, eString);
    }
    //subdivision
    subdivideBaseMesh(frame,
                      submeshIndex,
                      frameIndex,
                      rec,
                      params.intraGeoParams.subdivisionMethod,
                      params.liftingSubdivisionIterationCount);
    if (params.checksum) {
      auto&       frame = gof[frameIndex];
      Checksum    checksum;
      std::string eString =
        "VpsId: " + std::to_string(vps.getV3CParameterSetId()) + " Frame[ "
        + std::to_string(frameIndex) + " ] submesh["
        + std::to_string(submeshIndex) + "]\tRecSubdiv ";
      checksum.print(reconSubdivmeshes_[submeshIndex][frameIndex], eString);
    }
    if (!params.dracoMeshLossless) {
      auto rsubdiv = rec;
      std::swap(rsubdiv, frame.subdiv);
      const auto& mapping = frame.mapping;
      for (int32_t v = 0, vcount = frame.subdiv.pointCount(); v < vcount;
           ++v) {
        const auto vindex = mapping[v];
        assert(vindex >= 0 && vindex < vcount);
        frame.subdiv.setPoint(v, rsubdiv.point(vindex));
      }
    }

    if (params.encodeDisplacementType != 0) {
      rec.resizeNormals(rec.pointCount());
      rec.computeNormals();
      createDisplacements(frame, submeshIndex, frameIndex, rec, params);
    }

    //update reference list
    referenceFrameList_.insert(referenceFrameList_.begin(), frame);
    std::sort(referenceFrameList_.begin(),
              referenceFrameList_.end(),
              [](const VMCSubmesh a, const VMCSubmesh b) {
                return a.frameIndex > b.frameIndex;
              });  //closest first [...3,2,1,0]
    while (referenceFrameList_.size() > params.maxNumRefBmeshFrame) {
      referenceFrameList_.pop_back();
    }
  }
  return true;
}

bool
VMCEncoder::createDisplacements(vmesh::VMCSubmesh&            submesh,
                                int32_t                       submeshIndex,
                                int32_t                       frameIndex,
                                const TriangleMesh<MeshType>& rec,
                                const VMCEncoderParameters&   params) {
  std::cout << "create Displacement submesh[ " << submeshIndex << " ] Frame[ "
            << frameIndex << " ]\n";
  auto& submeshDisp = submesh.disp;
  computeDisplacements(submesh, submeshIndex, frameIndex, rec, params);
  computeForwardLinearLifting(submesh.disp,
                              submesh.subdivInfoLevelOfDetails,
                              submesh.subdivEdges,
                              pow(2, params.liftingLog2PredictionWeight),
                              pow(2, params.liftingLog2UpdateWeight),
                              params.liftingSkipUpdate,
                              params.liftingAdaptiveUpdateWeightFlag,
                              params.liftingUpdateWeightNumerator,
                              params.liftingUpdateWeightDenominator);
  quantizeDisplacements(submesh, params);
  if (params.displacementFillZerosFlag) { fillDisZeros(submesh, params); }

  if (params.checksum) {
    Checksum checksumRec;
    std::cout
      << "**********************************************************\n";
    std::string eString = "frame " + std::to_string(frameIndex)
                          + "\t(source)submeshDisp["
                          + std::to_string(submeshIndex) + "] ";
    checksumRec.print(submesh.disp, eString);
    std::cout
      << "**********************************************************\n";
  }
  return 0;
}
//============================================================================
void
VMCEncoder::placeTextures(int32_t                     frameIndex,
                          int32_t                     submeshIndex,
                          int32_t                     submeshCount,
                          Frame<uint8_t>&             textureSubmesh,
                          Frame<uint16_t>&            oneTrTexture,
                          Plane<uint8_t>&             occupancy,
                          Plane<uint8_t>&             oneOccupancy,
                          bool                        placeOccupancy,
                          const VMCEncoderParameters& encParams) {
  //place sub-texture on the frame image
  if (submeshCount == 1) {
    oneTrTexture = textureSubmesh;
    oneOccupancy = occupancy;
  } else {
    //|0|2|
    //|1| |
    for (int32_t i = 0; i < oneTrTexture.planeCount(); i++) {
      auto& plane = oneTrTexture.plane(i);
      for (int32_t y = 0; y < textureSubmesh.height(); y++) {
        for (int32_t x = 0; x < textureSubmesh.width(); x++) {
          auto v = textureSubmesh.plane(i).get(y, x);
          plane.set(y + subTextureVideoTL[submeshIndex].second,
                    x + subTextureVideoTL[submeshIndex].first,
                    v);
        }
      }
    }
    for (int32_t y = 0; y < occupancy.height(); y++) {
      for (int32_t x = 0; x < occupancy.width(); x++) {
        auto v = occupancy.get(y, x);
        oneOccupancy.set(y + subTextureVideoTL[submeshIndex].second,
                         x + subTextureVideoTL[submeshIndex].first,
                         v);
      }
    }
  }  //submeshCount>1
}

void
VMCEncoder::placeDisplacements(std::vector<std::vector<VMCSubmesh>>& encFrames,
                               const VMCEncoderParameters& encParams) {
  std::cout << "Place displacement on image \n";
  auto frameCount0 = (int)encFrames[0].size();
  //calculate geometry video width and height
  auto geometryVideoBlockSize = (1 << encParams.log2GeometryVideoBlockSize);
  const int32_t pixelsPerBlock =
    geometryVideoBlockSize * geometryVideoBlockSize;
  const auto widthDispVideo =
    encParams.geometryVideoWidthInBlocks * geometryVideoBlockSize;
  auto                 submeshCount = encFrames.size();
  std::vector<int32_t> maxBlockWidth(submeshCount, 0);
  std::vector<int32_t> maxBlockHeight(submeshCount, 0);
  std::vector<int32_t> submeshStartBlockY(submeshCount, 0);

  //determine the area size for submeshes over the frames
  //block stacking style:
  //xxo
  //++++
  //++
#if LOD_PACKING
  std::vector<int32_t> maxVertextCount(submeshCount, 0);
  for (size_t frameIndex = 0; frameIndex < frameCount0; frameIndex++) {
    for (size_t submeshIdx = 0; submeshIdx < submeshCount; submeshIdx++) {
      auto& dispRec     = encFrames[submeshIdx][frameIndex].disp;
      auto  vertexCount = (int32_t)dispRec.size();
      auto  numLods = encFrames[submeshIdx][0].subdivInfoLevelOfDetails.size();
      int32_t lodExtraPixels = 0;
      int     prevLodStart   = 0;
      for (int i = 0; i < numLods; i++) {
        int lodCount = encFrames[submeshIdx][frameIndex]
                         .subdivInfoLevelOfDetails[i]
                         .pointCount
                       - prevLodStart;
        lodExtraPixels +=
          ((lodCount + pixelsPerBlock - 1) / pixelsPerBlock) * pixelsPerBlock
          - lodCount;
        prevLodStart = encFrames[submeshIdx][frameIndex]
                         .subdivInfoLevelOfDetails[i]
                         .pointCount;
      }
      maxVertextCount[submeshIdx] =
        std::max(vertexCount + lodExtraPixels, maxVertextCount[submeshIdx]);
    }
  }
#else
  std::vector<int32_t> maxVertextCount(submeshCount, 0);
  for (size_t frameIndex = 0; frameIndex < frameCount0; frameIndex++) {
    for (size_t submeshIdx = 0; submeshIdx < submeshCount; submeshIdx++) {
      auto& dispRec     = encFrames[submeshIdx][frameIndex].disp;
      auto  vertexCount = (int32_t)dispRec.size();
      maxVertextCount[submeshIdx] =
        std::max(vertexCount, maxVertextCount[submeshIdx]);
    }
  }
#endif

  for (size_t submeshIdx = 0; submeshIdx < submeshCount; submeshIdx++) {
    auto blockCount = std::max(
      1, (maxVertextCount[submeshIdx] + pixelsPerBlock - 1) / pixelsPerBlock);
    maxBlockHeight[submeshIdx] =
      std::max(1,
               (blockCount + encParams.geometryVideoWidthInBlocks - 1)
                 / encParams.geometryVideoWidthInBlocks);
    if (((ColourSpace)encParams.displacementVideoChromaFormat
           == ColourSpace::YUV420p
         || (ColourSpace)encParams.displacementVideoChromaFormat
              == ColourSpace::YUV422p
         || (ColourSpace)encParams.displacementVideoChromaFormat
              == ColourSpace::YUV400p)
        && (!encParams.applyOneDimensionalDisplacement))
      maxBlockHeight[submeshIdx] *= 3;
    maxBlockWidth[submeshIdx] =
      std::min(blockCount, encParams.geometryVideoWidthInBlocks);
  }

  // set video height
  auto heightDispVideo = 0;
  for (size_t submeshIdx = 0; submeshIdx < submeshCount; submeshIdx++) {
    submeshStartBlockY[submeshIdx] = heightDispVideo;
    heightDispVideo += maxBlockHeight[submeshIdx] * geometryVideoBlockSize;
  }

  //geometryVideoSize is based on the number of displacement
  geometryVideoSize.first  = widthDispVideo;
  geometryVideoSize.second = heightDispVideo;

  //set patch width, height, and start position
  for (int frameIndex = 0; frameIndex < frameCount0; frameIndex++) {
    for (size_t submeshIdx = 0; submeshIdx < submeshCount; submeshIdx++) {
      auto& dispRec = encFrames[submeshIdx][frameIndex].disp;
      subGeometryVideoSize[submeshIdx].first =
        (encParams.encodeDisplacementType == 2
           ? (maxBlockWidth[submeshIdx] * geometryVideoBlockSize)
           : 0);
      subGeometryVideoSize[submeshIdx].second =
        (encParams.encodeDisplacementType == 2
           ? (maxBlockHeight[submeshIdx] * geometryVideoBlockSize)
           : 0);
      subGeometryVideoTL[submeshIdx].first = 0;
      if (submeshIdx == 0) subGeometryVideoTL[submeshIdx].second = 0;
      else
        subGeometryVideoTL[submeshIdx].second =
          (submeshStartBlockY[submeshIdx - 1]
           + subGeometryVideoSize[submeshIdx - 1].second);
    }  //submesh
  }    //frame

#if 1
  for (int frameIndex = 0; frameIndex < frameCount0; frameIndex++) {
    for (size_t submeshIdx = 0; submeshIdx < submeshCount; submeshIdx++) {
      auto& dispRec    = encFrames[submeshIdx][frameIndex].disp;
      int   blockCount = std::max(
        1, ((int)dispRec.size() + pixelsPerBlock - 1) / pixelsPerBlock);
      const auto displacementVideoHeightInBlocks =
        (blockCount + encParams.geometryVideoWidthInBlocks - 1)
        / encParams.geometryVideoWidthInBlocks;
      const auto origHeight =
        displacementVideoHeightInBlocks * geometryVideoBlockSize;

      std::cout << "\tframeIndex[" << frameIndex << "] submesh: " << submeshIdx
                << " #displacement: " << dispRec.size()
                << " #block: " << blockCount;
      std::cout << " submeshOrigHeight: " << origHeight << "\t";
      std::cout << " FinalsubmeshTL: " << subGeometryVideoTL[submeshIdx].first
                << "," << subGeometryVideoTL[submeshIdx].second << "\t";
      std::cout << " FinalsubmeshSize: "
                << subGeometryVideoSize[submeshIdx].first << "x"
                << subGeometryVideoSize[submeshIdx].second << "\n";
    }  //submesh
  }
#endif
}
//============================================================================
void
VMCEncoder::createParameterSets(
  std::vector<std::vector<VMCSubmesh>>& encFrames,  //[submesh][frame]
  V3cBitstream&                         syntax,
  V3CParameterSet&                      vps,
  int32_t                               aspsId,
  int32_t                               mspsId,
  const VMCEncoderParameters&           params) {
  std::cout << "\nCreate and Update parameter sets and atlas data "
               "sub-bitstream and basemesh sub-bitstream\n";
  if (params.checksum) {
    for (int32_t frameIndex = 0; frameIndex < encFrames[0].size();
         ++frameIndex) {
      for (int submeshIndex = 0; submeshIndex < encFrames.size();
           submeshIndex++) {
        auto&       frame = encFrames[submeshIndex][frameIndex];
        Checksum    checksum;
        std::string eString =
          "VpsId: " + std::to_string(vps.getV3CParameterSetId()) + " Frame[ "
          + std::to_string(frameIndex) + " ][" + std::to_string(submeshIndex)
          + "]\tbmstreamRecBase ";
        checksum.print(frame.base, eString);
      }
    }
    for (int32_t frameIndex = 0; frameIndex < encFrames[0].size();
         ++frameIndex) {
      for (int submeshIndex = 0; submeshIndex < encFrames.size();
           submeshIndex++) {
        Checksum    checksum;
        std::string eString =
          "VpsId: " + std::to_string(vps.getV3CParameterSetId()) + " Frame[ "
          + std::to_string(frameIndex) + " ][" + std::to_string(submeshIndex)
          + "]\tbmstreamRecSubdiv ";
        checksum.print(reconSubdivmeshes_[submeshIndex][frameIndex], eString);
      }
    }
  }
  //NOTE: Atlas patches are upated here
  auto&   adStream           = syntax.getAtlasDataStream();
  auto&   atLayer            = adStream.getAtlasTileLayerList();
  int32_t frameCountSubmesh0 = (int32_t)encFrames[0].size();
  if (params.encodeDisplacementType == 2) {
    placeDisplacements(encFrames, params);
  }
  auto submeshCount = encFrames.size();
  setSubtextureVideoSize(params, submeshCount);

  //Update AD (initialized in initialize())
  //update FrameWidth and FrameHeight for the geometry and the attributes
  vps.setFrameWidth(
    vps.getAtlasId(0),
    params.encodeDisplacementType != 2 ? 0 : geometryVideoSize.first);
  vps.setFrameHeight(
    vps.getAtlasId(0),
    params.encodeDisplacementType != 2 ? 0 : geometryVideoSize.second);
  auto& vmcExt = vps.getVpsVdmcExtension();
  if (params.encodeTextureVideo) {
    vmcExt.setVpsExtAttributeFrameWidth(
      !params.encodeTextureVideo ? 0 : params.textureWidth, 0, 0);
    vmcExt.setVpsExtAttributeFrameHeight(
      !params.encodeTextureVideo ? 0 : params.textureHeight, 0, 0);
  }
  AtlasSequenceParameterSetRbsp& asps =
    syntax.getAtlasDataStream().getAtlasSequenceParameterSet(
      aspsId);  //TODO: [PSIDX] aspsId=index?
  asps.setFrameWidth(params.encodeDisplacementType != 2
                       ? 0
                       : uint32_t(geometryVideoSize.first));
  asps.setFrameHeight(params.encodeDisplacementType != 2
                        ? 0
                        : uint32_t(geometryVideoSize.second));
  //TODO: [Magenta Syntax] it may need to be done fo multiple attributeIndices
  AspsVdmcExtension& vmcAspsExt = asps.getAsveExtension();
  if (params.encodeTextureVideo) {
    for (int attrIdx = 0; attrIdx < 1; attrIdx++) {
      vmcAspsExt.setAsveAttributeFrameWidth(
        attrIdx,
        !params.encodeTextureVideo ? 0 : (uint32_t)params.textureWidth);
      vmcAspsExt.setAsveAttributeFrameHeight(
        attrIdx,
        !params.encodeTextureVideo ? 0 : (uint32_t)params.textureHeight);
      if (encFrames.size() > 1)
        vmcAspsExt.setAsveDirectAttributeProjectionEnabledFlag(attrIdx, true);
    }
  }
  //for(size_t i=0; i<vmcAspsExt.getAspsVmcExtNumAttributeVideo(); i++){
  //  vmcAspsExt.setAspsVmcExtAttributeFrameWidth(i, !params.encodeTextureVideo? 0 : (uint32_t)params.textureWidth);
  //  vmcAspsExt.setAspsVmcExtAttributeFrameHeight(i, !params.encodeTextureVideo? 0 : (uint32_t)params.textureHeight);
  //}

  for (int32_t frameIdx = 0; frameIdx < frameCountSubmesh0; frameIdx++) {
    AtlasTileLayerRbsp& atl =
      syntax.getAtlasDataStream().getAtlasTileLayerList()[frameIdx];
    AtlasTileHeader& ath    = atl.getHeader();
    size_t           afpsId = ath.getAtlasFrameParameterSetId();
    auto& afps = syntax.getAtlasDataStream().getAtlasFrameParameterSet(afpsId);
    //check if any of the sub-meshes have a reference frame, if so, we change the tile from I_TILE to P_TILE
    std::vector<int32_t> refFrameIdx;
    for (int32_t submeshIdx = 0; submeshIdx < encFrames.size(); submeshIdx++) {
      if (encFrames[submeshIdx][frameIdx].submeshType == P_BASEMESH) {
        atl.getHeader().setType(
          (uint8_t)P_TILE);  //currently we only have one INTRA frame/tile
        refFrameIdx.push_back(
          encFrames[submeshIdx][frameIdx].referenceFrameIndex);
      }
    }
    if (refFrameIdx.size() > 0) {
      // set the tile as P_Tile
      ath.setType(P_TILE);
      //create the reference frame list for the ATH
      RefListStruct refList;
      refList.getNumRefEntries() = refFrameIdx.size();
      refList.allocate();
      for (size_t i = 0; i < refList.getNumRefEntries(); i++) {
        int afocDiff = -1;
        if (i == 0) {
          afocDiff = frameIdx - refFrameIdx[i];
        } else {
          afocDiff = refFrameIdx[i - 1] - refFrameIdx[i];
        }
        refList.getAbsDeltaAfocSt(i)      = std::abs(afocDiff);
        refList.getStrafEntrySignFlag(i)  = afocDiff < 0 ? false : true;
        refList.getStRefAtlasFrameFlag(i) = true;
      }
      ath.getRefListStruct() = refList;
      /*if (numRefIdxActive_ > 0) {
            bool bNumRefIdxActiveOverrideFlag = false;
            if (refFrameIdx.size() >= (afps.getNumRefIdxDefaultActiveMinus1())) {
                bNumRefIdxActiveOverrideFlag = (numRefIdxActive_ != afps.getNumRefIdxDefaultActiveMinus1() + 1);
            }
            else {
                bNumRefIdxActiveOverrideFlag = numRefIdxActive_ != context.getMaxNumRefAtlasFrame(getBestRefListIndexInAsps());
            }
            ath.getNumRefIdxActiveOverrideFlag() = bNumRefIdxActiveOverrideFlag;
            if (ath.getNumRefIdxActiveOverrideFlag()) ath.getNumRefIdxActiveMinus1() = numRefIdxActive_ - 1;
        }*/
    }
    int predIdx = 0;
    for (int32_t submeshIdx = 0; submeshIdx < encFrames.size(); submeshIdx++) {
      auto&   submesh = encFrames[submeshIdx][frameIdx];
      uint8_t patchType;
#if BUGFIX_ORTHOATLAS_INTER
      if (1)
#else
      if (submesh.submeshType == I_BASEMESH)
#endif
      {
        patchType = static_cast<uint8_t>(
          (atl.getHeader().getType() == I_TILE) ? I_INTRA : P_INTRA);
        auto& pid = atl.getDataUnit().getPatchInformationData(submeshIdx);
        pid.setPatchMode(patchType);
        auto& pdu = pid.getPatchDataUnit();
        pdu.setPduSubmeshId(
          submeshIdx);  //AJT::this needs to be written a way to take care of index vs. ID?

        pdu.setPduVertexCountMinus1(submesh.subdiv.pointCount());
        pdu.setPduFaceCountMinus1(submesh.subdiv.triangleCount());
        //pdu.setPdu3dOffsetU(uint32_t value);
        //pdu.setPdu3dOffsetV(uint32_t value);
        //pdu.setPdu3dOffsetD(uint32_t value);
        //pdu.setPdu3dRangeD(uint32_t value) ;
        // pdu.setPduLodEnabledFlag(bool value) { pduLodEnabledFlag_ = value; }
        //pdu.setPduLodScaleXMinus1(uint32_t value) { pduLodScaleXMinus1_ = value; }
        //pdu.setPduLodScaleYIdc(uint32_t value) { pduLodScaleYIdc_ = value; }

        //createPatchDataUnitOverwriteInformation(pdu);
        pdu.setPduSubdivisionOverrideFlag(false);
        pdu.setPduTransformMethodOverrideFlag(false);
        pdu.setPduTransformParametersOverrideFlag(false);

        pdu.setPduSubdivisionMethod(
          asps.getAsveExtension().getAsveSubdivisionMethod());
        pdu.setPduSubdivisionIterationCount(
          asps.getAsveExtension().getAsveSubdivisionIterationCount());
        pdu.setPduDisplacementCoordinateSystem(
          asps.getAsveExtension().getAsveDisplacementCoordinateSystem());
        pdu.setPduTransformMethod(
          asps.getAsveExtension().getAsveTransformMethod());

        if (params.encodeDisplacementType == 2) {
          pdu.setPduGeometry2dPosX(subGeometryVideoTL[submeshIdx].first);
          pdu.setPduGeometry2dPosY(subGeometryVideoTL[submeshIdx].second);
          pdu.setPduGeometry2dSizeXMinus1(
            subGeometryVideoSize[submeshIdx].first - 1);
          pdu.setPduGeometry2dSizeYMinus1(
            subGeometryVideoSize[submeshIdx].second - 1);
        } else {
          pdu.setPduGeometry2dPosX(0);
          pdu.setPduGeometry2dPosY(0);
          pdu.setPduGeometry2dSizeXMinus1(0);
          pdu.setPduGeometry2dSizeYMinus1(0);
        }
        if (params.encodeTextureVideo) {
          pdu.allocateAttributes(
            asps.getAsveExtension().getAsveNumAttributeVideo());
          for (int attrIdx = 0;
               attrIdx < asps.getAsveExtension().getAsveNumAttributeVideo();
               attrIdx++) {
            pdu.setPduAttributes2dPosX(attrIdx,
                                       subTextureVideoTL[submeshIdx].first);
            pdu.setPduAttributes2dPosY(attrIdx,
                                       subTextureVideoTL[submeshIdx].second);
            pdu.setPduAttributes2dSizeXMinus1(
              attrIdx, subTextureVideoSize[submeshIdx].first - 1);
            pdu.setPduAttributes2dSizeYMinus1(
              attrIdx, subTextureVideoSize[submeshIdx].second - 1);
          }
        }

        if (params.iDeriveTextCoordFromPos >= 1) {
          createAtlasMeshSubPatch(encFrames,
                                  submeshIdx,
                                  frameIdx,
                                  pdu.getTextureProjectionInformation(),
                                  params.packingScaling);
        }
      } else {
        patchType = static_cast<uint8_t>(P_INTER_MESH);
        auto& pid = atl.getDataUnit().getPatchInformationData(submeshIdx);
        pid.setPatchMode(patchType);
        auto& impdu = pid.getInterMeshPatchDataUnit();
        impdu.getRefIndex() =
          encFrames[submeshIdx][frameIdx].referenceFrameIndex;
        impdu.getRefPatchIndex() = submeshIdx - predIdx;
        predIdx += impdu.getRefPatchIndex() + 1;
      }
    }
    auto patchType = static_cast<uint8_t>(
      (atl.getHeader().getType() == I_TILE) ? I_END : P_END);
    atl.getDataUnit().addPatchInformationData(patchType);
  }

  //
  //Update MD (initialized in initialize())
  auto& smlList = syntax.getBaseMeshDataStream().getBaseMeshSubmeshLayerList();
  auto& bmfpsList =
    syntax.getBaseMeshDataStream().getBaseMeshFrameParameterSetList();
  for (int32_t smlIdx = 0; smlIdx < (int32_t)smlList.size(); smlIdx++) {
    BaseMeshSubmeshLayer& sml =
      syntax.getBaseMeshDataStream().getBaseMeshSubmeshLayerList()[smlIdx];
    auto  bmfpsId = sml.getSubmeshHeader().getSmhSubmeshFrameParameterSetId();
    auto& bmfpsSi = bmfpsList[bmfpsId].getSubmeshInformation();
    auto  submeshIdx =
      bmfpsSi.getBmsiSignalledSubmeshIdFlag()
         ? bmfpsSi.getBmsiSubmeshId(sml.getSubmeshHeader().getSmhId())
         : sml.getSubmeshHeader().getSmhId();
    int32_t frameIndexCalc = (int32_t)syntax.calculateMFOCval(smlList, smlIdx);
#if 0
    printf("(constructSmlRefListStruct) : frame%d submesh%d\treference frame index %d\n", frameIndexCalc, submeshIdx, encFrames[submeshIdx][frameIndexCalc].referenceFrameIndex);
#endif
    constructSmlRefListStruct(
      syntax,
      sml,
      (int32_t)submeshIdx,
      frameIndexCalc,
      encFrames[submeshIdx][frameIndexCalc].referenceFrameIndex);
  }
}

//==================================================
//constructSmlRefListStruct
//construct the reference list structure in submesh header
void
VMCEncoder::constructSmlRefListStruct(V3cBitstream&         syntax,
                                      BaseMeshSubmeshLayer& sml,
                                      int32_t               submeshIndex,
                                      int32_t               frameIndex,
                                      int32_t referenceFrameIndex) {
  int32_t numRefFrame = 1;
  //referenceFrameIndex = 0,1,2,3...31
  if (referenceFrameIndex < 0) {
    numRefFrame = 0;
    //TODO: [sw] referenceFrameIndex in SKIP (why does it change SKIP to I?)
    //sml.getSubmeshHeader().setSmhType(I_BASEMESH);
    sml.getSubmeshHeader().setSmhRefBasemeshFrameListMspsFlag(true);
    sml.getSubmeshHeader().setSmhRefMeshFrameListIdx(0);
    return;
  } else {
    // sml.getSubmeshHeader().setSmhType(P_BASEMESH);
  }
  size_t mfpsId = sml.getSubmeshHeader().getSmhSubmeshFrameParameterSetId();
  auto&  mfps =
    syntax.getBaseMeshDataStream().getBaseMeshFrameParameterSet(mfpsId);
  size_t mspsId = mfps.getBfpsMeshSequenceParameterSetId();
  auto&  msps =
    syntax.getBaseMeshDataStream().getBaseMeshSequenceParameterSet(mspsId);

#if 0  //constructSmlRefListStruct
  printf("(constructSmlRefListStruct) ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~\n");
  printf("(constructSmlRefListStruct) frame[%d] submeshp[%d] frame.referenceframeIndex:%d\n", frameIndex, submeshIndex, referenceFrameIndex);
  for(size_t refListIdx=0; refListIdx<msps.getBmspsNumRefMeshFrameListsInBmsps();refListIdx++){
    auto& refList = msps.getBmeshRefListStruct( refListIdx );
    int32_t mfocBase = frameIndex;
    for(size_t refIdx=0; refIdx<refList.getNumRefEntries(); refIdx++){
      int16_t deltaMfocSt = ( 2 * refList.getStrafEntrySignFlag( refIdx ) - 1 ) * refList.getAbsDeltaMfocSt( refIdx );
      auto refFrameIndex = mfocBase - deltaMfocSt;
      printf("BMSPSRefList[%zu][%zu] = %d-%d\t= %d\n", refListIdx, refIdx, mfocBase, (int16_t)deltaMfocSt, (int16_t)refFrameIndex);
      mfocBase = refFrameIndex;
    }
  }
  printf("(constructSmlRefListStruct) ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~\n");
#endif

  //Note: checking if refFrameIndex is present in msps.refList
  //Note: that refFrameIndex is different from refIndex smduInterRefIndex is refIndex. refList[refIndex] = refFrameIndex
  int16_t foundRefListIndex  = -1;
  int16_t foundRefFrameIndex = -1;
  int16_t foundRefIndex      = -1;
  for (size_t refListIdx = 0;
       refListIdx < msps.getBmspsNumRefMeshFrameListsInBmsps();
       refListIdx++) {
    auto&   refList  = msps.getBmeshRefListStruct(refListIdx);
    int32_t mfocBase = frameIndex;
    for (size_t refIdx = 0; refIdx < refList.getNumRefEntries(); refIdx++) {
      int16_t deltaMfocSt = (2 * refList.getStrafEntrySignFlag(refIdx) - 1)
                            * refList.getAbsDeltaMfocSt(refIdx);
      auto refFrameIndex = mfocBase - deltaMfocSt;
      mfocBase           = refFrameIndex;
      if (refFrameIndex == referenceFrameIndex) {
        foundRefListIndex  = refListIdx;
        foundRefIndex      = refIdx;
        foundRefFrameIndex = refFrameIndex;
        break;
      }
    }
  }
  if (foundRefListIndex != -1 && foundRefFrameIndex != -1) {
    sml.getSubmeshHeader().setSmhRefBasemeshFrameListMspsFlag(true);
    sml.getSubmeshHeader().setSmhRefMeshFrameListIdx(foundRefListIndex);
    sml.getSubmeshDataunitInter().setReferenceFrameIndex(foundRefIndex);
#if 0
    printf("frameIndex[%d] submeshIndex[%d] foundRefFrameIdx: mspsRefList[%d][%d]=%d\n", frameIndex, submeshIndex, foundRefListIndex, foundRefIndex, foundRefFrameIndex);
#endif
  } else {
    //new reference structure
    sml.getSubmeshHeader().setSmhRefBasemeshFrameListMspsFlag(false);
    MeshRefListStruct refList;
    refList.setNumRefEntries(numRefFrame);
    refList.allocate();
    for (size_t i = 0; i < refList.getNumRefEntries(); i++) {
      int mfocDiff = -1;
      if (i == 0) {
        mfocDiff = frameIndex - referenceFrameIndex;
      } else {
        mfocDiff = frameIndex - referenceFrameIndex;
      }
      refList.setAbsDeltaMfocSt(i, std::abs(mfocDiff));
      refList.setStrafEntrySignFlag(i, mfocDiff < 0 ? false : true);
      refList.setStRefMeshFrameFlag(i, true);
    }
    sml.getSubmeshHeader().setSmhRefListStruct(refList);
    sml.getSubmeshDataunitInter().setReferenceFrameIndex(0);
  }

  //size_t numActiveRefEntries=1;
  //refoc = afocbase - diff
  if (numRefFrame > 0) {
    bool bNumRefIdxActiveOverrideFlag = false;
    if ((uint32_t)numRefFrame
        >= (mfps.getBfpsNumRefIdxDefaultActiveMinus1())) {
      bNumRefIdxActiveOverrideFlag =
        ((uint32_t)numRefFrame
         != (mfps.getBfpsNumRefIdxDefaultActiveMinus1() + 1));
    } else {
      bNumRefIdxActiveOverrideFlag =
        numRefFrame
        != sml.getSubmeshHeader().getSmhRefListStruct().getNumRefEntries();
    }
    sml.getSubmeshHeader().setSmhNumRefIdxActiveOverrideFlag(
      bNumRefIdxActiveOverrideFlag);
    if (sml.getSubmeshHeader().getSmhNumRefIdxActiveOverrideFlag())
      sml.getSubmeshHeader().setSmhNumRefIdxActiveMinus1(numRefFrame - 1);
  }
}

//============================================================================
uint32_t
VMCEncoder::writeReconstructedMeshes(int32_t                     frameCount,
                                     int32_t                     submeshCount,
                                     V3CParameterSet&            vps,
                                     int32_t                     atlasIndex,
                                     int32_t                     frameOffset,
                                     const VMCEncoderParameters& params) {
  uint32_t faceCount = 0;
  for (int32_t frameIdx = 0; frameIdx < frameCount; frameIdx++) {
    TriangleMesh<MeshType> reconstructed;
    if (!params.dequantizeUV) {
      //cout<<"Normalize uv coordiantes frame stream[ "<<streamIdx<<" ]\n";
      auto bitDepthTexCoord =
        vps.getVpsVdmcExtension().getVpsExtMeshAttributeBitdepthMinus1(
          atlasIndex, 0)
        + 1;
      const auto scale = (1 << bitDepthTexCoord) - 1.0;
      for (int32_t submeshIdx = 0; submeshIdx < submeshCount; submeshIdx++) {
        auto&      submesh       = reconSubdivmeshes_[submeshIdx][frameIdx];
        const auto texCoordCount = submesh.texCoordCount();
        for (int32_t i = 0; i < texCoordCount; ++i) {
          submesh.setTexCoord(i, submesh.texCoord(i) * scale);
        }

        // Reconstruct normals
        if (!params.reconstructNormals) {
          for (auto& rec : reconSubdivmeshes_[submeshIdx]) {
            rec.resizeNormals(0);
          }
        }

      }  //submeshIdx
    }
    if (params.checksum) {
      if (submeshCount > 1) {
        std::cout << "***************************************************\n";
        std::cout << "***************************************************\n";
        for (size_t submeshIdx = 0; submeshIdx < submeshCount; submeshIdx++) {
          Checksum    checksum;
          std::string eString = "Frame[ " + std::to_string(frameIdx)
                                + " ]\tsubmesh[" + std::to_string(submeshIdx)
                                + "] recon";
          checksum.print(reconSubdivmeshes_[submeshIdx][frameIdx], eString);
        }
        std::cout << "***************************************************\n";
        std::cout << "***************************************************\n";
      }
    }
    if (submeshCount == 1) {
      reconstructed = reconSubdivmeshes_[0][frameIdx];
    } else {
      for (size_t submeshIdx = 0; submeshIdx < submeshCount; submeshIdx++) {
        reconstructed.append(reconSubdivmeshes_[submeshIdx][frameIdx]);
      }
    }
    faceCount += reconstructed.triangleCount();
    //checksum
    encChecksum_.add(reconstructed);

    std::cout << "save decoded mesh files\n\n";
    if (!reconstructedMeshPath_.empty()) {
      char fnameEncMesh[1024];
      char fnameEncMaterial[1024];
      char fnameEncTexture[1024];
      snprintf(fnameEncMesh,
               1024,
               reconstructedMeshPath_.c_str(),
               frameIdx + startFrame_ + frameOffset);
      Material<double> material;
      if (!reconstructedMaterialLibPath_.empty()) {
        snprintf(fnameEncTexture,
                 1024,
                 reconstructedTexturePath_.c_str(),
                 frameIdx + startFrame_ + frameOffset);
        snprintf(fnameEncMaterial,
                 1024,
                 reconstructedMaterialLibPath_.c_str(),
                 frameIdx + startFrame_ + frameOffset);
        material.texture = fnameEncTexture;
        material.save(fnameEncMaterial);
      }
      if (!reconstructedMaterialLibPath_.empty())
        reconstructed.setMaterialLibrary(fnameEncMaterial);
      reconstructed.save(fnameEncMesh);
    }
  }
  return faceCount;
}

void
VMCEncoder::adjustTextureCoordinates(int32_t                     frameCount,
                                     int32_t                     submeshCount,
                                     const VMCEncoderParameters& params) {
  //getMduAttributes2dPosX & getMduAttributes2dPosY is in [(0,0)~(videoWidth-1, videoHeight-1)]
  //it needs to be adjusted for [(0,0)~(textureParamWidth-1, textureParamHeight-1)]

  for (int32_t frameIdx = 0; frameIdx < frameCount; frameIdx++) {
    for (int32_t submeshIdx = 0; submeshIdx < submeshCount; submeshIdx++) {
      auto& submesh = reconSubdivmeshes_[submeshIdx][frameIdx];
      vmesh::adjustTextureCoordinates(submesh,
                                      subTextureVideoSize[submeshIdx].first,
                                      subTextureVideoSize[submeshIdx].second,
                                      subTextureVideoTL[submeshIdx].first,
                                      subTextureVideoTL[submeshIdx].second,
                                      params.textureWidth,
                                      params.textureHeight);
    }
  }
}

}  // namespace vmesh
