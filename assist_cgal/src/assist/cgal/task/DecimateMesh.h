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

#include <CGAL/Simple_cartesian.h>
#include <CGAL/Polyhedron_3.h>
#include <CGAL/IO/Polyhedron_iostream.h>
#include <CGAL/Polyhedron_incremental_builder_3.h>
#include <CGAL/boost/graph/graph_traits_Polyhedron_3.h>

// Simplification function
#include <CGAL/Surface_mesh_simplification/edge_collapse.h>

// Stop-condition policy
#include <CGAL/Surface_mesh_simplification/Policies/Edge_collapse/Count_stop_predicate.h>
#include <CGAL/Surface_mesh_simplification/Policies/Edge_collapse/Count_ratio_stop_predicate.h>
#include <assist/core/model/TaskPolicy.h>



namespace SMS = CGAL::Surface_mesh_simplification ;


namespace assist::cgal
{

class DecimateMesh : public core::TaskNode
{
public:
    typedef CGAL::Simple_cartesian<double> Kernel;
    typedef CGAL::Polyhedron_3<Kernel> Surface;
    typedef Surface::HalfedgeDS HalfedgeDS;
    typedef Kernel::Point_3 Point;

    typedef double Real;
//    typedef Vec3d Point;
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



public:
    DecimateMesh();
    virtual ~DecimateMesh() = default;


    virtual void execute(core::TaskEvent *);


    void computeNormals();


    void geometry_to_surface(Surface &s);
    void surface_to_geometry(Surface &s);
    bool testVertexAndFindIndex(const Vec3 &vertex, int &index);


    //Inputs
    core::DataLinkIn<VecCoord> d_inVertices; ///< List of vertices
    core::DataLinkIn<SeqTriangles> d_inTriangles; ///< List of triangles


    // Parameters
    core::Params<int> d_edgesTarget; ///< Desired number of edges after simplification
    core::Params<float> d_edgesRatio; ///< Ratio between the number of edges and number of initial edges

    // Outputs
    core::DataLinkOut<VecCoord> d_outVertices; ///< New vertices after decimation
    core::DataLinkOut<SeqTriangles> d_outTriangles; ///< New triangles after decimation
    core::DataLinkOut< std::vector<Vec3> > d_outNormals; ///< New normals after decimation

private:
    core::LocalTask::SPtr m_localTask;
};


template <class HDS>
class geometry_to_surface_op :  public CGAL::Modifier_base<HDS>
{
public:

    typedef HDS Halfedge_data_structure;

private:

    DecimateMesh::VecCoord m_vertices;
    DecimateMesh::SeqTriangles m_triangles;


public:

    geometry_to_surface_op(const DecimateMesh::VecCoord &vertices, const DecimateMesh::SeqTriangles &triangles)
    {
        m_vertices = vertices;
        m_triangles = triangles;
    }

    void operator()( HDS& hds)
    {
        size_t numVertices = m_vertices.size();
        size_t numTriangles = m_triangles.size();

        CGAL::Polyhedron_incremental_builder_3<DecimateMesh::HalfedgeDS> builder(hds, true);
        builder.begin_surface(numVertices, numTriangles);

        for (unsigned int i = 0; i < numVertices; i++)
        {
            builder.add_vertex( DecimateMesh::Point( m_vertices[i][0], m_vertices[i][1], m_vertices[i][2] ));
        }

        for (unsigned int i = 0; i < numTriangles; i++ )
        {
            builder.begin_facet();
            for ( int j = 0; j < 3; j++ )
            {
                builder.add_vertex_to_facet( m_triangles[i][j] );
            }
            std::cout << std::endl;
            builder.end_facet();
        }

        if (builder.check_unconnected_vertices())
        {
            builder.remove_unconnected_vertices();
        }

        builder.end_surface();
    }

};


} //cgal
