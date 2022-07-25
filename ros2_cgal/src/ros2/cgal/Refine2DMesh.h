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

#include <ros2/flow/BaseObject.h>
#include <ros2/flow/data/DataCallback.h>
#include <ros2/flow/data/DataFileName.h>
#include <ros2/flow/type/Quat.h>

namespace ros2::cgal
{


class Refine2DMesh : public flow::BaseObject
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


    DataCallback c_polyCallback;


public:
	Refine2DMesh();
	virtual ~Refine2DMesh() { };

    void init() override;
    void reinit();

    void doUpdate() ;
//    void draw(const sofa::core::visual::VisualParams*) override;


    //Inputs
    Data<VecCoord> d_points;
    Data<SeqEdges> d_edges;
    Data<VecReal> d_edgesData1;
    Data<VecReal> d_edgesData2;
    Data<VecCoord> d_seedPoints;
    Data<VecCoord> d_regionPoints;
    Data<bool> d_useInteriorPoints;

    //Outputs
    Data<VecCoord> d_newPoints;
    Data<SeqTriangles> d_newTriangles;
    Data<SeqEdges> d_newEdges;
    Data<VecReal> d_newEdgesData1;
    Data<VecReal> d_newEdgesData2;
	Data<std::vector<int> > d_trianglesRegion;
    Data<std::vector<PointID> > d_newBdPoints;

    //Parameters
	Data<double> p_shapeCriteria, p_sizeCriteria;
	Data<bool> p_viewSeedPoints;
	Data<bool> p_viewRegionPoints;


};


} //cgal
