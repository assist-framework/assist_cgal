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
#include <ros2/image/ImageData.h>
#include <ros2/image/ImageTransform.h>
//#include <ros2/cimg/CImgData.h>

#include <CGAL/version.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Mesh_triangulation_3.h>
#include <CGAL/Mesh_complex_3_in_triangulation_3.h>
#include <CGAL/Mesh_criteria_3.h>
#include <CGAL/Labeled_image_mesh_domain_3.h>
#include <CGAL/Mesh_domain_with_polyline_features_3.h>
#include <CGAL/make_mesh_3.h>
#include <CGAL/refine_mesh_3.h>
#include <CGAL/Image_3.h>
#include <CGAL/Weighted_point_3.h>

//CGAL
typedef CGAL::Exact_predicates_inexact_constructions_kernel K;

namespace ros2::cgal
{

using namespace ros2::image;


class MeshGenerationFromImage : public flow::BaseObject
{

public:

    typedef Vec3d Point;
    typedef Vec4u Tetra;
    typedef std::vector<Vec4u> SeqTetrahedra;
	// Domain
    // (we use exact intersection computation with Robust_intersection_traits_3)
    typedef CGAL::Mesh_domain_with_polyline_features_3<CGAL::Labeled_image_mesh_domain_3<CGAL::Image_3,K> >    Mesh_domain;
    typedef K::Point_3 Point3;

    typedef std::vector<Point3>	 Polyline;
    typedef std::list<Polyline>	 Polylines;

    // Triangulation
    typedef typename CGAL::Mesh_triangulation_3<Mesh_domain>::type Tr;
    typedef typename CGAL::Mesh_complex_3_in_triangulation_3<Tr,Mesh_domain::Corner_index,Mesh_domain::Curve_segment_index> C3t3;

    // Mesh Criteria
    typedef typename CGAL::Mesh_criteria_3<Tr> Mesh_criteria;
    typedef typename Mesh_criteria::Facet_criteria Facet_criteria;
    typedef typename Mesh_criteria::Cell_criteria Cell_criteria;

    typedef typename C3t3::Facet_iterator Facet_iterator;
    typedef typename C3t3::Cell_iterator Cell_iterator;

    typedef typename Tr::Finite_vertices_iterator Finite_vertices_iterator;
    typedef typename Tr::Vertex_handle Vertex_handle;
    typedef typename Tr::Point Point_3;
	typedef CGAL::Mesh_constant_domain_field_3<Mesh_domain::R,
                                           Mesh_domain::Index> Sizing_field;

    DataCallback c_imageCallback;

public:
    MeshGenerationFromImage() ;
    virtual ~MeshGenerationFromImage() { }

    void init() override;
    void doUpdate() ;


    //Inputs
    image::DataImage d_image; ///< image input
    Data< image::ImageTransform > d_transform; ///< 12-param vector for trans, rot, scale, ...
    Data<std::vector<Vec3d>> d_features; ///< features (1D) that will be preserved in the mesh

    //Outputs
    Data<std::vector<Vec3d> > d_newX0; ///< New Rest position coordinates from the tetrahedral generation
    Data<std::vector<Vec4u> > d_tetrahedra; ///< List of tetrahedra
    Data<std::vector<int> > d_tetraDomain; ///< domain of each tetrahedron
    Data<std::vector<double> > d_outputCellData; ///< Output cell data
    Data<bool> d_frozen; ///< true to prohibit recomputations of the mesh

    //Parameters
    Data<double> d_edgeSize; ///< Edge size criterium (needed for polyline features
    Data<double> d_facetAngle; ///< Lower bound for the angle in degrees of the surface mesh facets
    Data<double> d_facetSize; ///< Uniform upper bound for the radius of the surface Delaunay balls
    Data<double> d_facetApproximation; ///< Upper bound for the center-center distances of the surface mesh facets
    Data<double> d_cellRatio; ///< Upper bound for the radius-edge ratio of the tetrahedra
    Data<double> d_cellSize; ///< Uniform upper bound for the circumradii of the tetrahedra in the mesh
    Data< std::vector<int> > d_label; ///< label to be resized to a specific cellSize
    Data< std::vector<double> > d_labelCellSize; ///< Uniform upper bound for the circumradii of the tetrahedra in the mesh by label
    Data< std::vector<double> > d_labelCellData; ///< 1D cell data by label
    Data<bool> d_odt; ///< activate odt optimization
    Data<bool> d_lloyd; ///< activate lloyd optimization
    Data<bool> d_perturb; ///< activate perturb optimization
    Data<bool> d_exude; ///< activate exude optimization
    Data<int> d_odtMaxIt; ///< odt max iteration number
    Data<int> d_lloydMaxIt; ///< lloyd max iteration number
    Data<double> d_perturbMaxTime; ///< perturb maxtime
    Data<double> d_exudeMaxTime; ///< exude max time
    Data<int> d_ordering; ///< Output points and elements ordering (0 = none, 1 = longest bbox axis)

    // Display
//    Data<bool> d_drawTetras; ///< display generated tetra mesh

    std::vector<int> m_tetraDomainLabels;

};

} //cgal
