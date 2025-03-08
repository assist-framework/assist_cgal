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


class Refine2DMesh : public core::TaskNode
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

    typedef typename std::vector<Edge> SeqEdges;
    typedef typename std::vector<Triangle> SeqTriangles;
    typedef typename std::vector<Quad> SeqQuads;
    typedef typename std::vector<Tetra> SeqTetrahedra;


public:
	Refine2DMesh();
	virtual ~Refine2DMesh() = default;

    virtual void execute(core::TaskEvent *);

    //    void draw(const sofa::core::visual::VisualParams*) override;


    //Inputs
    core::DataLinkIn<VecCoord> d_points;
    core::DataLinkIn<SeqEdges> d_edges;
    core::DataLinkIn<VecReal> d_edgesData1;
    core::DataLinkIn<VecReal> d_edgesData2;
    core::DataLinkIn<VecCoord> d_seedPoints;
    core::DataLinkIn<VecCoord> d_regionPoints;

    //Outputs
    core::DataLinkOut<VecCoord> d_newPoints;
    core::DataLinkOut<SeqTriangles> d_newTriangles;
    core::DataLinkOut<SeqEdges> d_newEdges;
    core::DataLinkOut<VecReal> d_newEdgesData1;
    core::DataLinkOut<VecReal> d_newEdgesData2;
    core::DataLinkOut<std::vector<int> > d_trianglesRegion;
    core::DataLinkOut<std::vector<PointID> > d_newBdPoints;

    //Parameters
	core::Params<double>  p_sizeCriteria;
	core::Params<double> p_shapeCriteria;
    core::Params<bool> p_viewSeedPoints;
    core::Params<bool> p_viewRegionPoints;
    core::Params<bool> p_useInteriorPoints;
private:
    core::LocalTask::SPtr m_localTask;
};


} //cgal
