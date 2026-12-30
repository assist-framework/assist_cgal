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
#include <CGAL/point_generators_3.h>
#include <CGAL/algorithm.h>
#include <CGAL/Convex_hull_traits_3.h>
#include <CGAL/convex_hull_3.h>
#include <CGAL/Polyhedron_3.h>

namespace assist::cgal {

class TriangularConvexHull3D : public core::SimpleTaskNode
                             , public core::TaskRequirement_Connected
                             , public core::TaskInput_OnModification
                             , public core::TaskInput_OnTaskValidation  {
public:

    typedef double Real;
    typedef Vec3d Point;
    typedef Vec3d Vec3;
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


    //Inputs
    core::DataLinkIn<VecCoord> f_X0; ///< Rest position coordinates of the degrees of freedom

    //Outputs
    core::DataLinkOut<VecCoord> f_newX0; ///< New Rest position coordinates
    core::DataLinkOut<SeqTriangles> f_triangles; ///< List of triangles


    typedef CGAL::Exact_predicates_inexact_constructions_kernel  K;
    typedef CGAL::Convex_hull_traits_3<K>             Traits;
    typedef CGAL::Polyhedron_3<Traits> 			      Polyhedron_3;
    typedef Polyhedron_3::Vertex 			   		  Vertex;
    typedef Polyhedron_3::Vertex_iterator             Vertex_iterator;
    typedef Polyhedron_3::Vertex_handle 		      Vertex_handle;
    typedef Polyhedron_3::Facet_iterator              Facet_iterator;
    typedef Polyhedron_3::Facet                       Facet;
    typedef K::Segment_3                              Segment_3;

    // define point creator
    typedef K::Point_3                                Point_3;
    typedef CGAL::Creator_uniform_3<double, Point_3>  PointCreator;
    typedef Polyhedron_3::Halfedge_around_facet_circulator HF_circulator;

    TriangularConvexHull3D()
    : core::TaskRequirement_Connected(&f_newX0,&f_triangles)
    , core::TaskInput_OnModification(&f_X0)
    , f_X0( _init ("inputPoints", "Rest position coordinates of the degrees of freedom") )
    , f_newX0( _init ("outputPoints", "New Rest position coordinates") )
    , f_triangles(_init("outputTriangles", "List of triangles"))
    {}

    void on_modification(core::TaskEvent_Modification * ) override { execute(); }

    void on_validation(core::TaskEvent_TaskValidation * ) override { execute(); }

    void execute() {
        // Connections are restored one endpoint at a time. Do not start CGAL
        // while one output still has no backing data signal.
        if (!f_X0.isConnected() || !f_newX0.isConnected() || !f_triangles.isConnected())
            return;

        auto & cloudPoints = f_X0.getValue();
        auto & newPoints = f_newX0.beginEdit();
        auto & newTriangles = f_triangles.beginEdit();

        typename VecCoord::const_iterator cloudPointsIt;

        if ((!newPoints.empty()) || cloudPoints.empty()) return;

        //CGAL::Random_points_in_sphere_3<Point_3, PointCreator> gen(100.0);
        std::vector<Point_3> points;
        for (cloudPointsIt = cloudPoints.begin() ; cloudPointsIt != cloudPoints.end() ; cloudPointsIt++)
        {
            //std::cout << (*cloudPointsIt) << std::endl;
            Point_3 p((*cloudPointsIt)[0], (*cloudPointsIt)[1],(*cloudPointsIt)[2] );
    //		p[0] = (*cloudPointsIt)[0];
    //		p[1] = (*cloudPointsIt)[1];
    //		p[2] = (*cloudPointsIt)[2];

            points.push_back(p);
        }

        //CGAL::copy_n( gen, 2500, std::back_inserter(points) );

        // define object to hold convex hull
        CGAL::Object ch_object;

        // compute convex hull
        Polyhedron_3 P;
        CGAL::convex_hull_3(points.begin(), points.end(), P);

        newPoints.clear();

        Vertex_iterator vIt;
        Facet_iterator fIt;

        int inum = 0;
        CGAL::Unique_hash_map<Vertex_handle, int > V;
        V.clear();

        for (vIt = P.vertices_begin(); vIt != P.vertices_end() ; ++vIt)
        {
            V[vIt] = inum++;
            Point_3 pointCgal = vIt->point();

            Point p;
            p[0] = CGAL::to_double(pointCgal.x());
            p[1] = CGAL::to_double(pointCgal.y());
            p[2] = CGAL::to_double(pointCgal.z());

            newPoints.push_back(p);
        }

        newTriangles.clear();
        //triangles
        for (fIt = P.facets_begin(); fIt != P.facets_end() ; fIt++)
        {
            Triangle t;

            HF_circulator h = fIt->facet_begin();
            size_t order = 0;
            do
            {
                t[order] = V[h->vertex()];
                ++h;
                order++;
            }
            while( h != fIt->facet_begin()  && order < 3);

            newTriangles.push_back(t);
        }
        f_newX0.endEdit();
        f_triangles.endEdit();
    }


};

} //cgal
