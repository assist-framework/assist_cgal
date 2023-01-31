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

#include <ros2/flow/model/Base.h>
#include <ros2/flow/model/TaskNode.h>
#include <ros2/flow/type/FileName.h>
#include <ros2/flow/type/Quat.h>
#include <ros2/flow/type/vector.h>

namespace ros2::cgal
{


class Refine2DMesh : public flow::TaskNode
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

    virtual void execute() override;

    //    void draw(const sofa::core::visual::VisualParams*) override;


    //Inputs
    flow::DataLinkIn<VecCoord> d_points;
    flow::DataLinkIn<SeqEdges> d_edges;
    flow::DataLinkIn<VecReal> d_edgesData1;
    flow::DataLinkIn<VecReal> d_edgesData2;
    flow::DataLinkIn<VecCoord> d_seedPoints;
    flow::DataLinkIn<VecCoord> d_regionPoints;

    //Outputs
    flow::DataLinkOut<VecCoord> d_newPoints;
    flow::DataLinkOut<SeqTriangles> d_newTriangles;
    flow::DataLinkOut<SeqEdges> d_newEdges;
    flow::DataLinkOut<VecReal> d_newEdgesData1;
    flow::DataLinkOut<VecReal> d_newEdgesData2;
    flow::DataLinkOut<std::vector<int> > d_trianglesRegion;
    flow::DataLinkOut<std::vector<PointID> > d_newBdPoints;

    //Parameters
	flow::Params<double>  p_sizeCriteria;
	flow::Params<double> p_shapeCriteria;
    flow::Params<bool> p_viewSeedPoints;
    flow::Params<bool> p_viewRegionPoints;
    flow::Params<bool> p_useInteriorPoints;


};


} //cgal
