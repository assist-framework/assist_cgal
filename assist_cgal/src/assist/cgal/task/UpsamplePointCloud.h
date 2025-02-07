/******************************************************************************
*                 SOFA, Simulation Open-Framework Architecture                *
*                    (c) 2006 INRIA, USTL, UJF, CNRS, MGH                     *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU Lesser General Public License as published by    *
* the Free Software Foundation; either version 2.1 of the License, or (at     *
* your option) any later version.                                             *
*                                                                             *
* This program is distributed in the hope that it will be useful, but WITHOUT *
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
* FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License *
* for more details.                                                           *
*                                                                             *
* You should have received a copy of the GNU Lesser General Public License    *
* along with this program. If not, see <http://www.gnu.org/licenses/>.        *
*******************************************************************************
* Authors: The SOFA Team and external contributors (see Authors.txt)          *
*                                                                             *
* Contact information: contact@sofa-framework.org                             *
******************************************************************************/
#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/TaskNode.h>
#include <assist/core/type/FileName.h>
#include <assist/core/type/Quat.h>
#include <assist/core/type/vector.h>
#include <assist/core/model/TaskPolicy.h>

namespace assist::cgal
{

///
/// \brief The UpsamplePointCloud class generates a denser point cloud from an input point cloud
/// More info here: https://doc.cgal.org/latest/Point_set_processing_3/index.html#Point_set_processing_3Upsampling
///
class UpsamplePointCloud : public core::TaskNode
{
public:

    typedef double Real;
    typedef Vec3d Point;
    typedef Vec3d Coord;
    typedef typename std::vector<Coord> VecCoord;
    typedef typename std::vector<Real> VecReal;

    typedef unsigned PointID;
    typedef Vec2u Edge;
    typedef Vec3u Triangle;
    typedef Vec4u Quad;
    typedef Vec4u Tetra;

    typedef typename std::vector<Edge> SeqEdge;
    typedef typename std::vector<Triangle> SeqTriangles;
    typedef typename std::vector<Quad> SeqQuads;
    typedef typename std::vector<Tetra> SeqTetrahedra;

public:
    UpsamplePointCloud();
    virtual ~UpsamplePointCloud() = default;

    virtual void execute(core::TaskEvent *);

    //Inputs
    core::DataLinkIn<VecCoord> d_positionsIn; ///< Input point cloud positions
    core::DataLinkIn<VecCoord> d_normalsIn; ///< Input point cloud normals

    //Outputs
    core::DataLinkOut<VecCoord> d_positionsOut; ///< Output denser point cloud positions
    core::DataLinkOut<VecCoord> d_normalsOut; ///< Output normals of denser point cloud positions
};

} //cgal

