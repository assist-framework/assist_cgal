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
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/type/FileName.h>
#include <assist/core/type/Quat.h>
#include <assist/core/type/vector.h>
#include <assist/core/model/tasks/TaskInputs.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/edge_aware_upsample_point_set.h>

namespace assist::cgal
{

///
/// \brief The UpsamplePointCloud class generates a denser point cloud from an input point cloud
/// More info here: https://doc.cgal.org/latest/Point_set_processing_3/index.html#Point_set_processing_3Upsampling
///
class UpsamplePointCloud : public core::SimpleTaskNode
                         , public core::TaskRequirement_Connected
                         , public core::TaskInput_OnModification
                         , public core::TaskInput_OnTaskValidation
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

    //Inputs
    core::DataLinkIn<VecCoord> d_positionsIn; ///< Input point cloud positions
    core::DataLinkIn<VecCoord> d_normalsIn; ///< Input point cloud normals

    //Outputs
    core::DataLinkOut<VecCoord> d_positionsOut; ///< Output denser point cloud positions
    core::DataLinkOut<VecCoord> d_normalsOut; ///< Output normals of denser point cloud positions



    typedef CGAL::Exact_predicates_inexact_constructions_kernel Kernel;
    typedef Kernel::Point_3 Point_3;
    typedef Kernel::Vector_3 Vector_3;
    typedef std::pair<Point_3, Vector_3> Pwn;
    //typedef CGAL::Parallel_tag Concurrency_tag;
    typedef CGAL::Sequential_tag Concurrency_tag; // edge_aware_upsample_point_set does not compile with Parallel_tag (at least with cgal v5.3.1)



    UpsamplePointCloud()
        : core::TaskRequirement_Connected(&d_positionsIn, &d_normalsIn, &d_positionsOut, &d_normalsOut)
        , core::TaskInput_OnModification(&d_positionsIn, &d_normalsIn)
        , d_positionsIn(_init("position", "Input point cloud positions"))
        , d_normalsIn(_init("normals", "Input point cloud normals"))
        , d_positionsOut(_init("outputPosition", "Output denser point cloud positions"))
        , d_normalsOut(_init("outputNormals", "Output normals of denser point cloud"))
    {}

    void on_modification(core::TaskEvent_Modification *) override { execute(); }

    void on_validation(core::TaskEvent_TaskValidation *) override { execute(); }

    void execute()
    {

        auto & positionsIn = d_positionsIn.getValue();
        auto & normalsIn = d_normalsIn.getValue();
        auto & positionsOut = d_positionsOut.beginEdit();
        auto & normalsOut = d_normalsOut.beginEdit();

        std::vector<Pwn> points;
        auto pointMap = CGAL::First_of_pair_property_map<Pwn>();
        auto normalMap = CGAL::Second_of_pair_property_map<Pwn>();

        for (unsigned i = 0; i<positionsIn.size() ; i++)
        {
            Point_3 p( positionsIn[i][0], positionsIn[i][1], positionsIn[i][2] );
            Vector_3 n( normalsIn[i][0], normalsIn[i][1], normalsIn[i][2] );
            points.push_back(std::pair(p,n));
            put(pointMap, *points.begin(), p);
            put(normalMap, *points.begin(), n);
        }

        const double sharpness_angle = 25;   // control sharpness of the result.
        const double edge_sensitivity = 0;    // higher values will sample more points near the edges
        const double neighbor_radius = 0.25;  // initial size of neighborhood.
        const std::size_t number_of_output_points = points.size() * 4;

        CGAL::edge_aware_upsample_point_set<Concurrency_tag>(points,
                                                          std::back_inserter(points),
                                                          CGAL::parameters::point_map(CGAL::First_of_pair_property_map<Pwn>()).
                                                          normal_map(CGAL::Second_of_pair_property_map<Pwn>()).
                                                          sharpness_angle(sharpness_angle).
                                                          edge_sensitivity(edge_sensitivity).
                                                          neighbor_radius(neighbor_radius).
                                                          number_of_output_points(number_of_output_points));

        positionsOut.clear();
        normalsOut.clear();
        for (auto pos: points)
        {
            Point p;
            p[0] = CGAL::to_double(pos.first.x());
            p[1] = CGAL::to_double(pos.first.y());
            p[2] = CGAL::to_double(pos.first.z());

            positionsOut.push_back(p);

            Point n;
            n[0] = CGAL::to_double(pos.second.x());
            n[1] = CGAL::to_double(pos.second.y());
            n[2] = CGAL::to_double(pos.second.z());

            normalsOut.push_back(n);
        }
        d_positionsOut.endEdit();
        d_normalsOut.endEdit();
    }
};

} //cgal

