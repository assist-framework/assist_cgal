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

#include <CGAL/Simple_cartesian.h>
#include <CGAL/Polyhedron_3.h>
#include <CGAL/IO/Polyhedron_iostream.h>
#include <CGAL/Polyhedron_incremental_builder_3.h>
#include <CGAL/boost/graph/graph_traits_Polyhedron_3.h>

// Simplification function
#include <CGAL/Surface_mesh_simplification/edge_collapse.h>

// Stop-condition policy
#include <CGAL/Surface_mesh_simplification/Policies/Edge_collapse/Edge_count_stop_predicate.h>
#include <CGAL/Surface_mesh_simplification/Policies/Edge_collapse/Edge_count_ratio_stop_predicate.h>
#include <assist/core/model/tasks/TaskInputs.h>

namespace SMS = CGAL::Surface_mesh_simplification ;

namespace assist::cgal {




class DecimateMesh : public core::SimpleTaskNode
                   , public core::TaskRequirement_Connected
                   , public core::TaskInput_OnModification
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

    DecimateMesh()
        : core::TaskRequirement_Connected()
        , core::TaskInput_OnModification()
        , d_inVertices(_init("inputVertices", "List of vertices"))
        , d_inTriangles(_init("inputTriangles", "List of triangles"))
        , d_edgesTarget(_init("targetedNumberOfEdges", "Desired number of edges after simplification"))
        , d_edgesRatio(_init("targetedRatioOfEdges", "Ratio between the number of edges and number of initial edges"))
        , d_outVertices(_init("outputPoints", "New vertices after decimation") )
        , d_outTriangles(_init("outputTriangles", "New triangles after decimation") )
        , d_outNormals(_init("outputNormals", "New normals after decimation") )
    {
        // Register policies only after every referenced endpoint exists.
        addRequirementsConnected({&d_inVertices, &d_inTriangles,
                                  &d_outVertices, &d_outTriangles, &d_outNormals});
        addInputModification({&d_edgesTarget, &d_edgesRatio});
    }

    void on_modification(core::TaskEvent_Modification *) override { execute(); }

    void execute() {
        // Writes topology into CGAL containers
        Surface surface;
        geometry_to_surface(surface);

        // Edge collapse simplification method

        std::cout << "Initial mesh has " << d_inVertices.getValue().size() << " vertices and " << d_inTriangles.getValue().size() << " triangles." << std::endl
                   << "Processing mesh simplification..."<< std::endl;

        if (d_edgesTarget.getValue() != 0)
        {
            SMS::Edge_count_stop_predicate<Surface> stop(d_edgesTarget.getValue());
    #if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,5,0)
            SMS::edge_collapse(surface
                               ,stop
                       #if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,7,-1)
                               ,CGAL::parameters::vertex_index_map( get(CGAL::vertex_external_index,surface))
                       #else
                               , CGAL::vertex_index_map(get(CGAL::vertex_external_index, surface))
                       #endif // CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,7,0)
                               .halfedge_index_map( get(CGAL::halfedge_external_index,surface  )));
    #else
            SMS::edge_collapse(surface, stop, CGAL::vertex_index_map( boost::get(CGAL::vertex_external_index,surface)).edge_index_map( boost::get(CGAL::edge_external_index,surface  )));
    #endif // CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,5,0)

        }
        else if (d_edgesRatio.getValue() != 0)
        {
            SMS::Edge_count_ratio_stop_predicate<Surface> stop(d_edgesRatio.getValue());
    #if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,5,0)
            SMS::edge_collapse(surface
                               ,stop
                       #if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,7,-1)
                               ,CGAL::parameters::vertex_index_map( get(CGAL::vertex_external_index,surface))
                       #else
                               , CGAL::vertex_index_map(get(CGAL::vertex_external_index, surface))
                       #endif // CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,7,0)
                               .halfedge_index_map( get(CGAL::halfedge_external_index,surface  )));
    #else
            SMS::edge_collapse(surface, stop, CGAL::vertex_index_map( boost::get(CGAL::vertex_external_index,surface)).edge_index_map( boost::get(CGAL::edge_external_index,surface  )));
    #endif // CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,5,0)

        }
        else
        {
            std::cout << "You must add a stop condition using either targetedNumberOfEdges or targetedRatioOfEdges"<< std::endl ;
        }


        // Writes results from CGAL to SOFA
        surface_to_geometry(surface);

        // Computes normals
        computeNormals();


        std::cout << "DecimateMesh: Decimated mesh has " << d_outVertices.getValue().size() << " vertices and " << d_outTriangles.getValue().size() << " triangles." << std::endl;
        d_outVertices.endEdit();
        d_outTriangles.endEdit();
        d_outNormals.endEdit();
    }

    void computeNormals() {
        auto & outVertices = d_outVertices.getValue();
        auto & outTriangles = d_outTriangles.getValue();

        auto & outNormals = d_outNormals.beginEdit();


        for (unsigned int i=0; i<outVertices.size(); i++)
        {
            outNormals.push_back(Vec3(0, 0, 0));
        }

        for (unsigned int t=0; t<outTriangles.size(); t++)
        {
            Vec3 a = outVertices[ outTriangles[t][0] ];
            Vec3 b = outVertices[ outTriangles[t][1] ];
            Vec3 c = outVertices[ outTriangles[t][2] ];

            Vec3 z = cross(b-a, c-a);
            z.normalize();

            outNormals[outTriangles[t][0]] += z;
            outNormals[outTriangles[t][1]] += z;
            outNormals[outTriangles[t][2]] += z;
        }

        for (unsigned int i=0; i<outNormals.size(); i++)
        {
            outNormals[i].normalize();
        }
    }

    void geometry_to_surface(Surface &s) {
        const VecCoord &  inVertices = d_inVertices.getValue();
        const SeqTriangles & inTriangles = d_inTriangles.getValue();

        typedef Surface::HalfedgeDS HalfedgeDS;
        typedef geometry_to_surface_op< HalfedgeDS> GTSO;

        GTSO gen(inVertices, inTriangles);
        s.delegate(gen);
    }

    void surface_to_geometry(Surface &s) {
        auto & outVertices = d_outVertices.beginEdit();
        auto & outTriangles = d_outTriangles.beginEdit();

        for ( Surface::Facet_iterator fit( s.facets_begin() ), fend( s.facets_end() ); fit != fend; ++fit )
        {
            if ( fit->is_triangle() )
            {
                int indices[3];
                int tick = 0;

                Surface::Halfedge_around_facet_circulator hit( fit->facet_begin() ), hend( hit );
                do
                {
                    Point p = hit->vertex()->point();

                    if ( tick < 3 )
                    {
                        bool toBeAdded = testVertexAndFindIndex(Vec3(p.x(), p.y(), p.z()), indices[tick++]);
                        if (!toBeAdded)
                        {
                            outVertices.push_back(Coord(p.x(), p.y(), p.z()));
                        }
                    }
                    else
                    {
                        std::cerr << "We've got facets with more than 3 vertices even though the facet reported to be trianglular..." <<std::endl;
                    }

                }
                while( ++hit != hend );

                outTriangles.push_back( Triangle(indices[0], indices[1], indices[2]) );
            }
            else
            {
                std::cerr << "Skipping non-trianglular facet" << std::endl;
            }

        }
    }

    // --------------------------------------------------------------------------------------
    // Tests if a vertex is already in the list and returns its index if it was
    // Returns true if the vertex is in the list and false if it needs to be added
    // --------------------------------------------------------------------------------------
    bool testVertexAndFindIndex(const Vec3 &vertex, int &index) {
        const VecCoord & outVertices = d_outVertices.getValue();
        Vec3 outVertex;

        bool alreadyHere = false;

        for (unsigned int v=0; v< outVertices.size(); v++)
        {
            outVertex = Vec3(outVertices[v][0], outVertices[v][1], outVertices[v][2]);
            if ( (outVertex-vertex).norm() < 0.0000001)
            {
                alreadyHere = true;
                index = v;
            }
        }
        if (alreadyHere == false)
        {
            index = (int)outVertices.size();
        }

        return alreadyHere;
    }
};



} //cgal
