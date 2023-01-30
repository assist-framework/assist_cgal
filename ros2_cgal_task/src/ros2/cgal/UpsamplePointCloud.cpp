///******************************************************************************
//*                 SOFA, Simulation Open-Framework Architecture                *
//*                    (c) 2006 INRIA, USTL, UJF, CNRS, MGH                     *
//*                                                                             *
//* This program is free software; you can redistribute it and/or modify it     *
//* under the terms of the GNU Lesser General Public License as published by    *
//* the Free Software Foundation; either version 2.1 of the License, or (at     *
//* your option) any later version.                                             *
//*                                                                             *
//* This program is distributed in the hope that it will be useful, but WITHOUT *
//* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
//* FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License *
//* for more details.                                                           *
//*                                                                             *
//* You should have received a copy of the GNU Lesser General Public License    *
//* along with this program. If not, see <http://www.gnu.org/licenses/>.        *
//*******************************************************************************
//* Authors: The SOFA Team and external contributors (see Authors.txt)          *
//*                                                                             *
//* Contact information: contact@sofa-framework.org                             *
//******************************************************************************/
//
//#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
//#include <CGAL/edge_aware_upsample_point_set.h>
//
//#include <ros2/cgal/UpsamplePointCloud.h>
//#include <ros2/flow/ObjectFactory.h>
//
//namespace ros2::cgal {
//
//    int UpsamplePointCloudClass = flow::RegisterObject("UpsamplePointCloud")
//            .add<UpsamplePointCloud>();
//
//}
//
//namespace ros2::cgal
//{
//
//
//typedef CGAL::Exact_predicates_inexact_constructions_kernel Kernel;
//typedef Kernel::Point_3 Point_3;
//typedef Kernel::Vector_3 Vector_3;
//typedef std::pair<Point_3, Vector_3> Pwn;
////typedef CGAL::Parallel_tag Concurrency_tag;
//typedef CGAL::Sequential_tag Concurrency_tag; // edge_aware_upsample_point_set does not compile with Parallel_tag (at least with cgal v5.3.1)
//
//
//
//UpsamplePointCloud::UpsamplePointCloud()
//    : d_positionsIn(initData (&d_positionsIn, "position", "Input point cloud positions"))
//    , d_normalsIn(initData (&d_normalsIn, "normals", "Input point cloud normals"))
//    , d_positionsOut(initData (&d_positionsOut, "outputPosition", "Output denser point cloud positions"))
//    , d_normalsOut(initData (&d_normalsOut, "outputNormals", "Output normals of denser point cloud"))
//{
//
//    c_polyCallback.addInputs({&d_positionsIn,&d_normalsIn});
//    c_polyCallback.addCallback(std::bind(&UpsamplePointCloud::doUpdate,this));
//
//    d_positionsIn.setOption(flow::DataOption::IN|flow::DataOption::NO_SAVE);
//    d_normalsIn.setOption(flow::DataOption::IN|flow::DataOption::NO_SAVE);
//    d_positionsOut.setOption(flow::DataOption::OUT|flow::DataOption::NO_SAVE);
//    d_normalsOut.setOption(flow::DataOption::OUT|flow::DataOption::NO_SAVE);
//}
//
//
//
//
//void UpsamplePointCloud::doUpdate()
//{
//
//    auto positionsIn = d_positionsIn.getValue();
//    auto normalsIn = d_normalsIn.getValue();
//    auto positionsOut = d_positionsOut.beginEdit();
//    auto normalsOut = d_normalsOut.beginEdit();
//
//    std::vector<Pwn> points;
//    auto pointMap = CGAL::First_of_pair_property_map<Pwn>();
//    auto normalMap = CGAL::Second_of_pair_property_map<Pwn>();
//
//    for (unsigned i = 0; i<positionsIn.size() ; i++)
//    {
//        Point_3 p( positionsIn[i][0], positionsIn[i][1], positionsIn[i][2] );
//        Vector_3 n( normalsIn[i][0], normalsIn[i][1], normalsIn[i][2] );
//        points.push_back(std::pair(p,n));
//        put(pointMap, *points.begin(), p);
//        put(normalMap, *points.begin(), n);
//    }
//
//    const double sharpness_angle = 25;   // control sharpness of the result.
//    const double edge_sensitivity = 0;    // higher values will sample more points near the edges
//    const double neighbor_radius = 0.25;  // initial size of neighborhood.
//    const std::size_t number_of_output_points = points.size() * 4;
//
//    CGAL::edge_aware_upsample_point_set<Concurrency_tag>(points,
//                                                      std::back_inserter(points),
//                                                      CGAL::parameters::point_map(CGAL::First_of_pair_property_map<Pwn>()).
//                                                      normal_map(CGAL::Second_of_pair_property_map<Pwn>()).
//                                                      sharpness_angle(sharpness_angle).
//                                                      edge_sensitivity(edge_sensitivity).
//                                                      neighbor_radius(neighbor_radius).
//                                                      number_of_output_points(number_of_output_points));
//
//    positionsOut->clear();
//    normalsOut->clear();
//    for (auto pos: points)
//    {
//        Point p;
//        p[0] = CGAL::to_double(pos.first.x());
//        p[1] = CGAL::to_double(pos.first.y());
//        p[2] = CGAL::to_double(pos.first.z());
//
//        positionsOut->push_back(p);
//
//        Point n;
//        n[0] = CGAL::to_double(pos.second.x());
//        n[1] = CGAL::to_double(pos.second.y());
//        n[2] = CGAL::to_double(pos.second.z());
//
//        normalsOut->push_back(n);
//    }
//}
//
//} //cgal
//
