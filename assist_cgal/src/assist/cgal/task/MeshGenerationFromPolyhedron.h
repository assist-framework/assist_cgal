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

#define CGAL_MESH_3_VERBOSE 0

#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/TaskNode.h>
#include <assist/core/type/FileName.h>
#include <assist/core/type/Quat.h>

#include <CGAL/version.h>

#include <CGAL/Polyhedron_3.h>
#include <CGAL/Polyhedron_incremental_builder_3.h>
#include <assist/core/type/vector.h>
#include <assist/core/model/TaskPolicy.h>


namespace assist::cgal
{

class MeshGenerationFromPolyhedron : public core::TaskNode
{
public:

    typedef Vec3d Point;
    typedef Vec3d Coord;
    typedef typename std::vector<Coord> VecCoord;

    typedef Vec3u Triangle;
    typedef Vec4u Quad;
    typedef Vec4u Tetra;

    typedef typename std::vector<Triangle> SeqTriangles;
    typedef typename std::vector<Quad> SeqQuads;
    typedef typename std::vector<Tetra> SeqTetrahedra;


public:
    MeshGenerationFromPolyhedron();
    virtual ~MeshGenerationFromPolyhedron() = default ;

    virtual void execute(core::TaskEvent *);



    //Inputs
    core::DataLinkIn<VecCoord> f_X0; ///< Rest position coordinates of the degrees of freedom
    core::DataLinkIn<SeqTriangles> f_triangles; ///< List of triangles
    core::DataLinkIn<SeqQuads> f_quads; ///< List of quads (if no triangles)

    //Outputs
    core::DataLinkOut<VecCoord> f_newX0; ///< New Rest position coordinates from the tetrahedral generation
    core::DataLinkOut<SeqTetrahedra> f_tetrahedra; ///< List of tetrahedra

    //Parameters
    core::Params<bool> frozen; ///< true to prohibit recomputations of the mesh
    core::Params<double> facetAngle; ///< Lower bound for the angle in degrees of the surface mesh facets
    core::Params<double> facetSize; ///< Uniform upper bound for the radius of the surface Delaunay balls
    core::Params<double> facetApproximation; ///< Upper bound for the center-center distances of the surface mesh facets
    core::Params<double> cellRatio; ///< Upper bound for the radius-edge ratio of the tetrahedra
    core::Params<double> cellSize; ///< Uniform upper bound for the circumradii of the tetrahedra in the mesh
#if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,8,0)
    core::Params<double> sharpEdgeAngle; ///< Threshold angle to detect sharp edges in input surface (activated with CGAL 3.8+ if sharpEdgeSize > 0)
    core::Params<double> sharpEdgeSize; ///< Meshing size for sharp feature edges (activated with CGAL 3.8+ if sharpEdgeSize > 0)
#endif
    core::Params<bool> odt; ///< activate odt optimization
    core::Params<bool> lloyd; ///< activate lloyd optimization
    core::Params<bool> perturb; ///< activate perturb optimization
    core::Params<bool> exude; ///< activate exude optimization
    core::Params<int> odt_max_it; ///< odt max iteration number
    core::Params<int> lloyd_max_it; ///< lloyd max iteration number
    core::Params<double> perturb_max_time; ///< perturb maxtime
    core::Params<double> exude_max_time; ///< exude max time
    core::Params<int> ordering; ///< output points and elements ordering (0 = none, 1 = longest bbox axis)
    core::Params<bool> constantMeshProcess; ///< deterministic choice of first point used in meshing process (true = constant output / false = variable output)
    core::Params<unsigned int> meshingSeed; ///< seed used when picking first point in meshing process

//    // Display
//    sofa::core::objectmodel::Data<bool> drawTetras; ///< display generated tetra mesh
//    sofa::core::objectmodel::Data<bool> drawSurface; ///< display input surface mesh
//
    // A modifier creating a triangle with the incremental builder.
    template <class HDS>
    class AddTriangles : public CGAL::Modifier_base<HDS>
    {
    public:
        const VecCoord& points;
        const SeqTriangles& triangles;
        const SeqQuads& quads;

        AddTriangles(const VecCoord& points, const SeqTriangles& triangles, const SeqQuads& quads)
            : points(points), triangles(triangles), quads(quads) {}

        void operator()( HDS& hds)
        {
            typedef typename HDS::Vertex   Vertex;
            typedef typename Vertex::Point CPoint;
            // Postcondition: `hds' is a valid polyhedral surface.
            CGAL::Polyhedron_incremental_builder_3<HDS> polyhedronBuilder( hds, true);

            if (!triangles.empty() || !quads.empty())
            {
                //we assume that the point iterator gives point in ascendant order (0,.. n+1...)
                //std::map<int, Vertex_handle> s2cVertices;

                //polyhedronBuilder.begin_surface(points.size(), triangles.size()+quads.size());
                polyhedronBuilder.begin_surface(points.size(), triangles.size()+2*quads.size());

                for (typename VecCoord::const_iterator itVertex = points.begin() ; itVertex != points.end() ; ++itVertex)
                {
                    Point p = (*itVertex);
                    polyhedronBuilder.add_vertex( CPoint(p[0], p[1], p[2]));
                }

                for (SeqTriangles::const_iterator itTriangle = triangles.begin() ; itTriangle != triangles.end() ; ++itTriangle)
                {
                    Triangle t = (*itTriangle);

                    polyhedronBuilder.begin_facet();
                    polyhedronBuilder.add_vertex_to_facet( t[0]);
                    polyhedronBuilder.add_vertex_to_facet( t[1]);
                    polyhedronBuilder.add_vertex_to_facet( t[2]);
                    polyhedronBuilder.end_facet();

                }
                for (SeqQuads::const_iterator itQuad = quads.begin() ; itQuad != quads.end() ; ++itQuad)
                {
                    Quad t = (*itQuad);

                    polyhedronBuilder.begin_facet();
                    polyhedronBuilder.add_vertex_to_facet( t[0]);
                    polyhedronBuilder.add_vertex_to_facet( t[1]);
                    polyhedronBuilder.add_vertex_to_facet( t[2]);
                    // polyhedronBuilder.add_vertex_to_facet( t[3]);
                    polyhedronBuilder.end_facet();

                    polyhedronBuilder.begin_facet();
                    polyhedronBuilder.add_vertex_to_facet( t[0]);
                    polyhedronBuilder.add_vertex_to_facet( t[2]);
                    polyhedronBuilder.add_vertex_to_facet( t[3]);
                    polyhedronBuilder.end_facet();

                }
                if ( polyhedronBuilder.check_unconnected_vertices() )
                {
                    std::cout << "Remove unconnected vertices" << std::endl;
                    polyhedronBuilder.remove_unconnected_vertices();
                }

                polyhedronBuilder.end_surface();
            }
        }
    };

private:
    core::LocalTask::SPtr m_localTask;
};


} //cgal
